//! Virtual sensors from the accelerometer and gyroscope, computed on the hub:
//! attitude (Mahony's filter), gravity, linear acceleration, the game rotation
//! vector, gyroscope bias learned while still, steps, device orientation, and
//! motion, stillness and significant motion.

use libm::{asinf, atan2f, fabsf, sqrtf};

const G: f32 = 9.806_65;

/// Mahony's complementary filter: the accelerometer pulls the gyroscope's
/// integrated attitude towards gravity.
pub struct Attitude {
    /// Quaternion w, x, y, z: from the device frame to the world frame.
    pub q: [f32; 4],
    integral: [f32; 3],
}

impl Attitude {
    const KP: f32 = 1.0;
    const KI: f32 = 0.02;
    /// How hard the field pulls the heading: slower than gravity, since
    /// magnetic disturbances are common indoors.
    const KM: f32 = 0.5;

    pub const fn new() -> Self {
        Attitude { q: [1.0, 0.0, 0.0, 0.0], integral: [0.0; 3] }
    }

    /// Start from the attitude the accelerometer gives (yaw unknown, so zero).
    pub fn align(&mut self, acc: [f32; 3]) {
        let n = sqrtf(acc.iter().map(|c| c * c).sum());
        if n < 0.1 {
            return;
        }
        let a = acc.map(|c| c / n);
        // The rotation taking `a` to the vertical: [1 + a·z, a × z].
        let q = if a[2] > -0.999 { [1.0 + a[2], a[1], -a[0], 0.0] } else { [0.0, 1.0, 0.0, 0.0] };
        let m = sqrtf(q.iter().map(|c| c * c).sum());
        self.q = q.map(|c| c / m);
        self.integral = [0.0; 3];
    }

    /// Gravity's direction in the device frame (unit).
    pub fn down(&self) -> [f32; 3] {
        let [w, x, y, z] = self.q;
        [2.0 * (x * z - w * y), 2.0 * (w * x + y * z), w * w - x * x - y * y + z * z]
    }

    /// Start from the attitude gravity and the magnetic field give.
    pub fn align_with_field(&mut self, acc: [f32; 3], field: [f32; 3]) {
        match geomagnetic(acc, field) {
            Some(q) => {
                self.q = q;
                self.integral = [0.0; 3];
            }
            None => self.align(acc),
        }
    }

    /// One step: gyroscope in rad/s, accelerometer in m/s², `dt` in seconds.
    pub fn update(&mut self, gyro: [f32; 3], acc: [f32; 3], dt: f32) {
        self.update_with_field(gyro, acc, None, dt);
    }

    /// One step, the magnetic field (any unit) pulling the heading towards
    /// magnetic north; it does not touch the tilt.
    pub fn update_with_field(&mut self, gyro: [f32; 3], acc: [f32; 3], field: Option<[f32; 3]>, dt: f32) {
        let mut g = gyro;
        if let Some(m) = field.and_then(unit) {
            // The field in the world, its horizontal part turned to north (y),
            // back in the device: the error is the turn between it and `m`,
            // about the vertical only.
            let h = rotate(self.q, m);
            let b = [0.0, sqrtf(h[0] * h[0] + h[1] * h[1]), h[2]];
            let w = rotate_back(self.q, b);
            let e = cross(m, w);
            let up = self.down();
            let along = dot(e, up);
            for i in 0..3 {
                g[i] += Self::KM * along * up[i];
            }
        }
        let norm = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
        if norm > 0.1 {
            let a = [acc[0] / norm, acc[1] / norm, acc[2] / norm];
            let v = self.down();
            let e = [a[1] * v[2] - a[2] * v[1], a[2] * v[0] - a[0] * v[2], a[0] * v[1] - a[1] * v[0]];
            for i in 0..3 {
                self.integral[i] += Self::KI * e[i] * dt;
                g[i] += Self::KP * e[i] + self.integral[i];
            }
        }
        let [w, x, y, z] = self.q;
        let h = 0.5 * dt;
        let q = [
            w + h * (-x * g[0] - y * g[1] - z * g[2]),
            x + h * (w * g[0] + y * g[2] - z * g[1]),
            y + h * (w * g[1] - x * g[2] + z * g[0]),
            z + h * (w * g[2] + x * g[1] - y * g[0]),
        ];
        let n = sqrtf(q.iter().map(|c| c * c).sum());
        self.q = q.map(|c| c / n);
    }

    pub fn gravity(&self) -> [f32; 3] {
        self.down().map(|c| c * G)
    }
}

fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn unit(v: [f32; 3]) -> Option<[f32; 3]> {
    let n = sqrtf(dot(v, v));
    (n > 1e-6).then(|| v.map(|c| c / n))
}

/// The rotation matrix of a device-to-world quaternion, by rows.
fn matrix(q: [f32; 4]) -> [[f32; 3]; 3] {
    let [w, x, y, z] = q;
    [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
    ]
}

/// A device vector in the world.
fn rotate(q: [f32; 4], v: [f32; 3]) -> [f32; 3] {
    let r = matrix(q);
    [dot(r[0], v), dot(r[1], v), dot(r[2], v)]
}

/// A world vector in the device.
fn rotate_back(q: [f32; 4], v: [f32; 3]) -> [f32; 3] {
    let r = matrix(q);
    core::array::from_fn(|i| r[0][i] * v[0] + r[1][i] * v[1] + r[2][i] * v[2])
}

/// The quaternion of a rotation matrix (rows: the world's axes in the device).
fn from_matrix(r: [[f32; 3]; 3]) -> [f32; 4] {
    let trace = r[0][0] + r[1][1] + r[2][2];
    let q = if trace > 0.0 {
        let s = sqrtf(trace + 1.0) * 2.0;
        [0.25 * s, (r[2][1] - r[1][2]) / s, (r[0][2] - r[2][0]) / s, (r[1][0] - r[0][1]) / s]
    } else if r[0][0] > r[1][1] && r[0][0] > r[2][2] {
        let s = sqrtf(1.0 + r[0][0] - r[1][1] - r[2][2]) * 2.0;
        [(r[2][1] - r[1][2]) / s, 0.25 * s, (r[0][1] + r[1][0]) / s, (r[0][2] + r[2][0]) / s]
    } else if r[1][1] > r[2][2] {
        let s = sqrtf(1.0 + r[1][1] - r[0][0] - r[2][2]) * 2.0;
        [(r[0][2] - r[2][0]) / s, (r[0][1] + r[1][0]) / s, 0.25 * s, (r[1][2] + r[2][1]) / s]
    } else {
        let s = sqrtf(1.0 + r[2][2] - r[0][0] - r[1][1]) * 2.0;
        [(r[1][0] - r[0][1]) / s, (r[0][2] + r[2][0]) / s, (r[1][2] + r[2][1]) / s, 0.25 * s]
    };
    // One hemisphere, as Android's rotation vectors keep w >= 0.
    let q = if q[0] < 0.0 { q.map(|c| -c) } else { q };
    let n = sqrtf(q.iter().map(|c| c * c).sum());
    q.map(|c| c / n)
}

/// The attitude from gravity (the accelerometer at rest) and the magnetic
/// field alone, as Android's `getRotationMatrix`: east is field × up, north is
/// up × east. None when they are (nearly) parallel or missing.
pub fn geomagnetic(acc: [f32; 3], field: [f32; 3]) -> Option<[f32; 4]> {
    let up = unit(acc)?;
    let east = unit(cross(field, up))?;
    let north = cross(up, east);
    Some(from_matrix([east, north, up]))
}

/// Android's orientation sensor from an attitude: azimuth (0-360, clockwise
/// from magnetic north), pitch and roll, in degrees, as `getOrientation`.
pub fn azimuth_pitch_roll(q: [f32; 4]) -> [f32; 3] {
    let r = matrix(q);
    let degrees = 180.0 / core::f32::consts::PI;
    let mut azimuth = atan2f(r[0][1], r[1][1]) * degrees;
    if azimuth < 0.0 {
        azimuth += 360.0;
    }
    let pitch = asinf((-r[2][1]).clamp(-1.0, 1.0)) * degrees;
    let roll = atan2f(-r[2][0], r[2][2]) * degrees;
    [azimuth, pitch, roll]
}

/// Learns the gyroscope's bias while the phone lies still.
pub struct Bias {
    pub bias: [f32; 3],
    sum: [f32; 3],
    count: u32,
    pub calibrated: bool,
}

impl Bias {
    /// Rad/s and m/s² of deviation still counted as still.
    const STILL_GYRO: f32 = 0.05;
    const STILL_ACC: f32 = 0.15;
    const SAMPLES: u32 = 100;

    pub const fn new() -> Self {
        Bias { bias: [0.0; 3], sum: [0.0; 3], count: 0, calibrated: false }
    }

    /// Feed a raw gyroscope sample and the accelerometer's deviation from 1 g.
    pub fn update(&mut self, raw: [f32; 3], acc_deviation: f32) {
        let centred = [raw[0] - self.bias[0], raw[1] - self.bias[1], raw[2] - self.bias[2]];
        let still = centred.iter().all(|c| fabsf(*c) < Self::STILL_GYRO || !self.calibrated)
            && acc_deviation < Self::STILL_ACC
            && raw.iter().all(|c| fabsf(*c) < 0.3);
        if !still {
            self.sum = [0.0; 3];
            self.count = 0;
            return;
        }
        for i in 0..3 {
            self.sum[i] += raw[i];
        }
        self.count += 1;
        if self.count == Self::SAMPLES {
            self.bias = self.sum.map(|s| s / Self::SAMPLES as f32);
            self.calibrated = true;
            self.sum = [0.0; 3];
            self.count = 0;
        }
    }

    pub fn correct(&self, raw: [f32; 3]) -> [f32; 3] {
        [raw[0] - self.bias[0], raw[1] - self.bias[1], raw[2] - self.bias[2]]
    }
}

/// Steps: peaks of the linear acceleration's magnitude.
pub struct Steps {
    pub count: u32,
    smooth: f32,
    above: bool,
    last_ns: u64,
}

impl Steps {
    const THRESHOLD: f32 = 1.2;
    const RESET: f32 = 0.6;
    const MIN_INTERVAL_NS: u64 = 250_000_000;

    pub const fn new() -> Self {
        Steps { count: 0, smooth: 0.0, above: false, last_ns: 0 }
    }

    /// True when this sample completes a step.
    pub fn update(&mut self, linear: [f32; 3], now_ns: u64) -> bool {
        let magnitude = sqrtf(linear.iter().map(|c| c * c).sum());
        self.smooth += 0.3 * (magnitude - self.smooth);
        if !self.above && self.smooth > Self::THRESHOLD && now_ns > self.last_ns + Self::MIN_INTERVAL_NS {
            self.above = true;
            self.last_ns = now_ns;
            self.count += 1;
            return true;
        }
        if self.above && self.smooth < Self::RESET {
            self.above = false;
        }
        false
    }
}

/// Device orientation as Android numbers it: 0 portrait, 1 landscape (turned
/// left), 2 upside down, 3 landscape (turned right); with hysteresis.
pub fn orientation(gravity: [f32; 3], previous: u8) -> u8 {
    let (x, y) = (gravity[0], gravity[1]);
    if fabsf(x) < 3.0 && fabsf(y) < 3.0 {
        return previous;
    }
    let candidate = if fabsf(y) > fabsf(x) {
        if y > 0.0 { 0 } else { 2 }
    } else if x > 0.0 {
        1
    } else {
        3
    };
    let margin = fabsf(fabsf(x) - fabsf(y));
    if candidate != previous && margin < 1.5 { previous } else { candidate }
}

/// Moving or still, over the last second or so.
pub struct Motion {
    energy: f32,
    pub moving: bool,
    pub since_ns: u64,
}

impl Motion {
    pub const fn new() -> Self {
        Motion { energy: 0.0, moving: false, since_ns: 0 }
    }

    /// True when the state changes.
    pub fn update(&mut self, linear: [f32; 3], now_ns: u64) -> bool {
        let magnitude = sqrtf(linear.iter().map(|c| c * c).sum());
        self.energy += 0.05 * (magnitude - self.energy);
        let moving = if self.moving { self.energy > 0.2 } else { self.energy > 0.5 };
        if moving != self.moving {
            self.moving = moving;
            self.since_ns = now_ns;
            return true;
        }
        false
    }
}

/// For the status log: half-second steps, windows compared, and the
/// smallest cosine of a turn seen (times 1000).
pub static TILT_STEPS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
pub static TILT_WINDOWS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
pub static TILT_MIN_COS_X1000: core::sync::atomic::AtomicI32 = core::sync::atomic::AtomicI32::new(1000);

/// Android's tilt detector: an event when the direction of gravity, averaged
/// over the last 2 s, has turned by 35° or more since the sensor was enabled
/// or since the last event. The average slides in steps of half a second.
pub struct Tilt {
    buckets: [[f32; 3]; 4],
    counts: [u32; 4],
    bucket: usize,
    bucket_start: u64,
    filled: usize,
    reference: Option<[f32; 3]>,
}

impl Tilt {
    const STEP_NS: u64 = 500_000_000;
    /// cos 35°.
    const COS_TURN: f32 = 0.819_152;

    pub const fn new() -> Self {
        Tilt { buckets: [[0.0; 3]; 4], counts: [0; 4], bucket: 0, bucket_start: 0, filled: 0, reference: None }
    }

    /// Start again, keeping the reference: after a pause in the samples.
    pub fn restart(&mut self, now_ns: u64) {
        self.buckets = [[0.0; 3]; 4];
        self.counts = [0; 4];
        self.filled = 0;
        self.bucket_start = now_ns;
    }

    /// Forget the reference too: the sensor was enabled afresh.
    pub fn reset(&mut self) {
        *self = Tilt::new();
    }

    /// True when this acceleration sample completes a tilt.
    pub fn update(&mut self, acc: [f32; 3], now_ns: u64) -> bool {
        if self.bucket_start == 0 {
            self.bucket_start = now_ns;
        }
        for (sum, a) in self.buckets[self.bucket].iter_mut().zip(acc) {
            *sum += a;
        }
        self.counts[self.bucket] += 1;
        if now_ns < self.bucket_start + Self::STEP_NS {
            return false;
        }
        // A bucket is full: with four, the average covers two seconds.
        self.filled = (self.filled + 1).min(4);
        self.bucket = (self.bucket + 1) % 4;
        self.bucket_start = now_ns;
        let window = self.filled == 4;
        TILT_STEPS.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
        let mut average = [0.0f32; 3];
        let n: u32 = self.counts.iter().sum();
        for b in &self.buckets {
            for (avg, v) in average.iter_mut().zip(b) {
                *avg += v;
            }
        }
        self.buckets[self.bucket] = [0.0; 3];
        self.counts[self.bucket] = 0;
        if !window || n == 0 {
            return false;
        }
        let norm = sqrtf(average.iter().map(|c| c * c).sum());
        if norm == 0.0 {
            return false;
        }
        let direction = average.map(|c| c / norm);
        match self.reference {
            None => {
                self.reference = Some(direction);
                false
            }
            Some(r) => {
                let cos = r.iter().zip(direction).map(|(a, b)| a * b).sum::<f32>();
                TILT_WINDOWS.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
                TILT_MIN_COS_X1000.fetch_min((cos * 1000.0) as i32, core::sync::atomic::Ordering::Relaxed);
                if cos <= Self::COS_TURN {
                    self.reference = Some(direction);
                    true
                } else {
                    false
                }
            }
        }
    }
}

/// A double chop (Motorola's flashlight gesture): two sharp swings of the
/// phone, 150-1000 ms apart. Tried by hand on 2026-12-05: it worked but missed
/// some gestures, so the peak threshold came down from 12 to 10 m/s² and the
/// longest gap went up from 0.7 to 1 s.
pub struct Chop {
    first_ns: Option<u64>,
    last_peak_ns: u64,
    quiet_until: u64,
    above: bool,
}

impl Chop {
    const PEAK: f32 = 8.0;
    const RELEASE: f32 = 4.0;
    const MIN_GAP_NS: u64 = 100_000_000;
    const MAX_GAP_NS: u64 = 1_200_000_000;
    const REFRACTORY_NS: u64 = 1_500_000_000;

    pub const fn new() -> Self {
        Chop { first_ns: None, last_peak_ns: 0, quiet_until: 0, above: false }
    }

    /// True when this sample completes a double chop.
    pub fn update(&mut self, linear: [f32; 3], now_ns: u64) -> bool {
        let magnitude = sqrtf(linear.iter().map(|c| c * c).sum());
        if now_ns < self.quiet_until {
            return false;
        }
        if self.above {
            if magnitude < Self::RELEASE {
                self.above = false;
            }
            return false;
        }
        if magnitude < Self::PEAK {
            if self.first_ns.is_some_and(|t| now_ns > t + Self::MAX_GAP_NS) {
                self.first_ns = None;
            }
            return false;
        }
        self.above = true;
        self.last_peak_ns = now_ns;
        match self.first_ns {
            Some(t) if now_ns >= t + Self::MIN_GAP_NS && now_ns <= t + Self::MAX_GAP_NS => {
                self.first_ns = None;
                self.quiet_until = now_ns + Self::REFRACTORY_NS;
                true
            }
            _ => {
                self.first_ns = Some(now_ns);
                false
            }
        }
    }
}
