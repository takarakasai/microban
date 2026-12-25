//! What is on screen: the pad's current state plus a short history.

use std::{
    collections::{BTreeSet, VecDeque},
    time::{Duration, Instant},
};

use evdev::AbsoluteAxisCode as Abs;

use crate::pad::{axis_name, key_name, Input, Msg, Pad};

const HISTORY: usize = 200;

/// One entry in the button panel. D-pad directions come from an axis.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Control {
    Button(u16),
    Hat { axis: u16, negative: bool },
}

const HATS: [(Control, &str); 4] = [
    (Control::Hat { axis: Abs::ABS_HAT0Y.0, negative: true }, "Up"),
    (Control::Hat { axis: Abs::ABS_HAT0Y.0, negative: false }, "Down"),
    (Control::Hat { axis: Abs::ABS_HAT0X.0, negative: true }, "Left"),
    (Control::Hat { axis: Abs::ABS_HAT0X.0, negative: false }, "Right"),
];

impl Control {
    pub fn code_text(self) -> String {
        match self {
            Control::Button(code) => format!("{code:#05x}"),
            Control::Hat { axis, negative } => {
                let name = if axis == Abs::ABS_HAT0X.0 { "HATX" } else { "HATY" };
                format!("{name}{}", if negative { '-' } else { '+' })
            }
        }
    }
}

pub struct Entry {
    pub at: Duration,
    pub text: String,
    pub down: bool,
}

pub struct App {
    pub pad: Option<Pad>,
    pub message: String,
    pub history: VecDeque<Entry>,
    /// Controls that have been pressed at least once, for checking them all.
    pub seen: BTreeSet<Control>,
    pub reports_per_sec: u32,
    started: Instant,
    window: Instant,
    reports: u32,
}

impl App {
    pub fn new() -> Self {
        let now = Instant::now();
        Self {
            pad: None,
            message: "ゲームパッドを探しています...".into(),
            history: VecDeque::new(),
            seen: BTreeSet::new(),
            reports_per_sec: 0,
            started: now,
            window: now,
            reports: 0,
        }
    }

    pub fn controls(&self) -> Vec<(Control, String)> {
        let Some(pad) = &self.pad else { return Vec::new() };
        let mut out: Vec<(Control, String)> = match pad.layout {
            Some(l) => l.buttons.iter().map(|&(c, n)| (Control::Button(c), n.into())).collect(),
            None => pad
                .keys
                .iter()
                .map(|&c| (Control::Button(c), key_name(c).trim_start_matches("BTN_").into()))
                .collect(),
        };
        for (hat, name) in HATS {
            let Control::Hat { axis, .. } = hat else { continue };
            if pad.axes.iter().any(|a| a.code == axis) {
                out.push((hat, name.into()));
            }
        }
        out
    }

    pub fn is_pressed(&self, control: Control) -> bool {
        let Some(pad) = &self.pad else { return false };
        match control {
            Control::Button(code) => pad.pressed.contains(&code),
            Control::Hat { axis, negative } => pad
                .axes
                .iter()
                .find(|a| a.code == axis)
                .is_some_and(|a| if negative { a.value < 0 } else { a.value > 0 }),
        }
    }

    /// Forget which buttons were pressed and clear the history.
    pub fn reset(&mut self) {
        self.seen.clear();
        self.history.clear();
    }

    /// Update the report rate. Returns true when the number changed.
    pub fn tick(&mut self) -> bool {
        let elapsed = self.window.elapsed();
        if elapsed < Duration::from_secs(1) {
            return false;
        }
        let rate = (self.reports as f64 / elapsed.as_secs_f64()).round() as u32;
        let changed = rate != self.reports_per_sec;
        self.reports_per_sec = rate;
        self.reports = 0;
        self.window = Instant::now();
        changed
    }

    /// Returns true when the screen needs drawing again.
    pub fn apply(&mut self, msg: Msg) -> bool {
        match msg {
            Msg::Waiting(text) => {
                let changed = self.message != text;
                self.message = text;
                changed
            }
            Msg::Connected(pad) => {
                self.log(format!("接続: {}", pad.name), true);
                self.pad = Some(pad);
                true
            }
            Msg::Disconnected(reason) => {
                self.log("切断".into(), false);
                self.message = format!("切断されました ({reason})");
                self.pad = None;
                true
            }
            Msg::Inputs(inputs) => {
                for input in inputs {
                    self.input(input);
                }
                true
            }
        }
    }

    fn input(&mut self, input: Input) {
        match input {
            Input::Report => self.reports += 1,
            Input::Button { code, value } => {
                let Some(pad) = &mut self.pad else { return };
                // value 2 is auto-repeat, which is not a new press
                if value == 2 {
                    return;
                }
                pad.pressed.retain(|&c| c != code);
                if value != 0 {
                    pad.pressed.push(code);
                }
                self.changed(Control::Button(code), value != 0);
            }
            Input::Axis { code, value } => {
                let hats = HATS.map(|(hat, _)| (hat, self.is_pressed(hat)));
                let Some(pad) = &mut self.pad else { return };
                if let Some(axis) = pad.axes.iter_mut().find(|a| a.code == code) {
                    axis.value = value;
                }
                for (hat, before) in hats {
                    let now = self.is_pressed(hat);
                    if now != before {
                        self.changed(hat, now);
                    }
                }
            }
        }
    }

    fn changed(&mut self, control: Control, down: bool) {
        let name = self
            .controls()
            .into_iter()
            .find(|(c, _)| *c == control)
            .map_or_else(|| "?".into(), |(_, n)| n);
        if down {
            self.seen.insert(control);
        }
        let state = if down { "down" } else { "up" };
        self.log(format!("{name:<9}{:<6} {state}", control.code_text()), down);
    }

    fn log(&mut self, text: String, down: bool) {
        self.history.push_front(Entry { at: self.started.elapsed(), text, down });
        self.history.truncate(HISTORY);
    }
}

/// One line of `--raw` output.
pub fn raw_line(pad: &Pad, input: Input) -> Option<String> {
    match input {
        Input::Report => None,
        Input::Button { code, value } => {
            let label = pad
                .layout
                .and_then(|l| l.buttons.iter().find(|b| b.0 == code))
                .map_or("", |b| b.1);
            Some(format!("KEY {code:#05x} {:<14} {value:>6}  {label}", key_name(code)))
        }
        Input::Axis { code, value } => {
            let label = pad.layout.map_or("", |l| match code {
                c if c == l.left.0 => "Left X",
                c if c == l.left.1 => "Left Y",
                c if c == l.right.0 => "Right X",
                c if c == l.right.1 => "Right Y",
                c if c == l.l2 => "L2",
                c if c == l.r2 => "R2",
                c if c == Abs::ABS_HAT0X.0 => "D-pad X",
                c if c == Abs::ABS_HAT0Y.0 => "D-pad Y",
                _ => "",
            });
            Some(format!("ABS {code:#05x} {:<14} {value:>6}  {label}", axis_name(code)))
        }
    }
}
