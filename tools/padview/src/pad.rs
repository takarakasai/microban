//! Finding a gamepad through evdev and reading it in a background thread.

use std::{
    fs, io,
    path::{Path, PathBuf},
    sync::mpsc::Sender,
    thread,
    time::Duration,
};

use evdev::{AbsoluteAxisCode as Abs, Device, EventType, KeyCode};

const RETRY: Duration = Duration::from_millis(500);
const SONY: u16 = 0x054c;
const DUALSENSE: u16 = 0x0ce6;
const DUALSENSE_EDGE: u16 = 0x0df2;

/// Which evdev code means what. The same DualSense reports different codes
/// depending on the kernel driver that handles it.
#[derive(Debug)]
pub struct Layout {
    pub name: &'static str,
    pub buttons: &'static [(u16, &'static str)],
    pub left: (u16, u16),
    pub right: (u16, u16),
    pub l2: u16,
    pub r2: u16,
}

/// Plain HID driver: buttons are numbered in the order of the HID descriptor,
/// so names such as BTN_SOUTH do NOT match the physical position.
pub static DUALSENSE_GENERIC: Layout = Layout {
    name: "DualSense (hid-generic)",
    buttons: &[
        (0x131, "Cross"),
        (0x132, "Circle"),
        (0x130, "Square"),
        (0x133, "Triangle"),
        (0x134, "L1"),
        (0x135, "R1"),
        (0x136, "L2"),
        (0x137, "R2"),
        (0x13a, "L3"),
        (0x13b, "R3"),
        (0x138, "Create"),
        (0x139, "Options"),
        (0x13c, "PS"),
        (0x13d, "Touchpad"),
    ],
    left: (Abs::ABS_X.0, Abs::ABS_Y.0),
    right: (Abs::ABS_Z.0, Abs::ABS_RZ.0),
    l2: Abs::ABS_RX.0,
    r2: Abs::ABS_RY.0,
};

/// Sony's driver (kernel 5.12 and later, when CONFIG_HID_PLAYSTATION is set).
pub static DUALSENSE_PLAYSTATION: Layout = Layout {
    name: "DualSense (hid-playstation)",
    buttons: &[
        (0x130, "Cross"),
        (0x131, "Circle"),
        (0x134, "Square"),
        (0x133, "Triangle"),
        (0x136, "L1"),
        (0x137, "R1"),
        (0x138, "L2"),
        (0x139, "R2"),
        (0x13d, "L3"),
        (0x13e, "R3"),
        (0x13a, "Create"),
        (0x13b, "Options"),
        (0x13c, "PS"),
    ],
    left: (Abs::ABS_X.0, Abs::ABS_Y.0),
    right: (Abs::ABS_RX.0, Abs::ABS_RY.0),
    l2: Abs::ABS_Z.0,
    r2: Abs::ABS_RZ.0,
};

pub fn detect_layout(vendor: u16, product: u16, keys: &[u16]) -> Option<&'static Layout> {
    if vendor != SONY || !matches!(product, DUALSENSE | DUALSENSE_EDGE) {
        return None;
    }
    // hid-playstation leaves BTN_C out; hid-generic numbers straight through it.
    if keys.contains(&KeyCode::BTN_C.0) {
        Some(&DUALSENSE_GENERIC)
    } else {
        Some(&DUALSENSE_PLAYSTATION)
    }
}

#[derive(Clone, Debug)]
pub struct Axis {
    pub code: u16,
    pub min: i32,
    pub max: i32,
    pub value: i32,
}

impl Axis {
    /// 0.0 ..= 1.0
    pub fn unit(&self) -> f64 {
        let span = (self.max as f64 - self.min as f64).max(1.0);
        ((self.value as f64 - self.min as f64) / span).clamp(0.0, 1.0)
    }

    /// -1.0 ..= 1.0
    pub fn centered(&self) -> f64 {
        self.unit() * 2.0 - 1.0
    }
}

#[derive(Clone, Debug)]
pub struct Pad {
    pub name: String,
    pub path: PathBuf,
    pub bus: String,
    pub vendor: u16,
    pub product: u16,
    pub layout: Option<&'static Layout>,
    pub keys: Vec<u16>,
    pub pressed: Vec<u16>,
    pub axes: Vec<Axis>,
}

impl Pad {
    fn read(path: &Path, dev: &Device) -> io::Result<Self> {
        let id = dev.input_id();
        let keys: Vec<u16> = dev
            .supported_keys()
            .map(|k| k.iter().map(|k| k.0).collect())
            .unwrap_or_default();
        Ok(Self {
            name: dev.name().unwrap_or("(no name)").to_string(),
            path: path.to_path_buf(),
            bus: id.bus_type().to_string(),
            vendor: id.vendor(),
            product: id.product(),
            layout: detect_layout(id.vendor(), id.product(), &keys),
            pressed: dev.get_key_state()?.iter().map(|k| k.0).collect(),
            axes: dev
                .get_absinfo()?
                .map(|(code, a)| Axis {
                    code: code.0,
                    min: a.minimum(),
                    max: a.maximum(),
                    value: a.value(),
                })
                .collect(),
            keys,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Input {
    Button { code: u16, value: i32 },
    Axis { code: u16, value: i32 },
    /// End of one report from the pad.
    Report,
}

pub enum Msg {
    /// No pad yet. The text tells the user what to do.
    Waiting(String),
    Connected(Pad),
    Inputs(Vec<Input>),
    Disconnected(String),
}

fn is_gamepad(dev: &Device) -> bool {
    let button = dev
        .supported_keys()
        .is_some_and(|k| k.contains(KeyCode::BTN_SOUTH) || k.contains(KeyCode::BTN_TRIGGER));
    let stick = dev
        .supported_absolute_axes()
        .is_some_and(|a| a.contains(Abs::ABS_X) && a.contains(Abs::ABS_Y));
    button && stick
}

pub struct Scan {
    pub pads: Vec<(PathBuf, Device)>,
    /// Nodes that exist but may not be opened by this user.
    pub denied: usize,
}

pub fn scan() -> Scan {
    let mut paths: Vec<PathBuf> = fs::read_dir("/dev/input")
        .into_iter()
        .flatten()
        .flatten()
        .map(|e| e.path())
        .filter(|p| event_number(p).is_some())
        .collect();
    paths.sort_by_key(|p| event_number(p));
    let mut found = Scan { pads: Vec::new(), denied: 0 };
    for path in paths {
        match Device::open(&path) {
            Ok(dev) if is_gamepad(&dev) => found.pads.push((path, dev)),
            Ok(_) => {}
            Err(e) if e.kind() == io::ErrorKind::PermissionDenied => found.denied += 1,
            Err(_) => {}
        }
    }
    found
}

fn event_number(path: &Path) -> Option<u32> {
    path.file_name()?.to_str()?.strip_prefix("event")?.parse().ok()
}

pub const DENIED_HINT: &str = "/dev/input を読む権限がありません。\n\
    sudo usermod -aG input $USER を実行して、SSHに入り直してください。\n\
    すぐ試すだけなら sudo を付けて起動しても動きます。";

const NOT_FOUND_HINT: &str = "ゲームパッドを待っています...\n\
    PSボタンを押して接続してください。つながると自動で表示します。\n\
    接続の確認: bluetoothctl info <MACアドレス>";

fn open(wanted: Option<&Path>) -> Result<(PathBuf, Device), String> {
    if let Some(path) = wanted {
        return match Device::open(path) {
            Ok(dev) => Ok((path.to_path_buf(), dev)),
            Err(e) if e.kind() == io::ErrorKind::PermissionDenied => Err(DENIED_HINT.into()),
            Err(e) => Err(format!("{} を待っています... ({e})", path.display())),
        };
    }
    let found = scan();
    match found.pads.into_iter().next() {
        Some(pad) => Ok(pad),
        None if found.denied > 0 => Err(DENIED_HINT.into()),
        None => Err(NOT_FOUND_HINT.into()),
    }
}

/// Read pads forever, reconnecting whenever the pad comes back.
/// Returns once the receiving side is gone.
pub fn run(wanted: Option<PathBuf>, tx: Sender<Msg>) {
    loop {
        let msg = match open(wanted.as_deref()) {
            Err(hint) => Msg::Waiting(hint),
            Ok((path, mut dev)) => match Pad::read(&path, &dev) {
                Err(e) => Msg::Disconnected(e.to_string()),
                Ok(pad) => {
                    if tx.send(Msg::Connected(pad)).is_err() {
                        return;
                    }
                    match forward(&mut dev, &tx) {
                        Some(e) => Msg::Disconnected(e.to_string()),
                        None => return,
                    }
                }
            },
        };
        if tx.send(msg).is_err() {
            return;
        }
        thread::sleep(RETRY);
    }
}

/// Returns the read error, or None when the receiving side is gone.
fn forward(dev: &mut Device, tx: &Sender<Msg>) -> Option<io::Error> {
    loop {
        let inputs: Vec<Input> = match dev.fetch_events() {
            Ok(events) => events
                .filter_map(|e| match e.event_type() {
                    EventType::KEY => Some(Input::Button { code: e.code(), value: e.value() }),
                    EventType::ABSOLUTE => Some(Input::Axis { code: e.code(), value: e.value() }),
                    EventType::SYNCHRONIZATION if e.code() == 0 => Some(Input::Report),
                    _ => None,
                })
                .collect(),
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => return Some(e),
        };
        if tx.send(Msg::Inputs(inputs)).is_err() {
            return None;
        }
    }
}

pub fn key_name(code: u16) -> String {
    format!("{:?}", KeyCode(code))
}

pub fn axis_name(code: u16) -> String {
    format!("{:?}", Abs(code))
}
