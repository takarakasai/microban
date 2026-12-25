use ratatui::{backend::TestBackend, Terminal};

use crate::{
    app::{raw_line, App, Control},
    pad::{detect_layout, Axis, Input, Msg, Pad, DUALSENSE_GENERIC, DUALSENSE_PLAYSTATION},
    ui,
};

fn dualsense() -> Pad {
    let keys: Vec<u16> = (0x130..=0x13d).collect();
    let axis = |code, min, max, value| Axis { code, min, max, value };
    Pad {
        name: "Wireless Controller".into(),
        path: "/dev/input/event5".into(),
        bus: "BUS_BLUETOOTH".into(),
        vendor: 0x054c,
        product: 0x0ce6,
        layout: detect_layout(0x054c, 0x0ce6, &keys),
        keys,
        pressed: vec![],
        axes: vec![
            axis(0, 0, 255, 128),
            axis(1, 0, 255, 128),
            axis(2, 0, 255, 128),
            axis(3, 0, 255, 0),
            axis(4, 0, 255, 0),
            axis(5, 0, 255, 128),
            axis(0x10, -1, 1, 0),
            axis(0x11, -1, 1, 0),
        ],
    }
}

fn connected(pad: Pad) -> App {
    let mut app = App::new();
    app.apply(Msg::Connected(pad));
    app
}

fn screen(app: &App) -> String {
    let mut t = Terminal::new(TestBackend::new(80, 24)).unwrap();
    t.draw(|f| ui::draw(f, app)).unwrap();
    t.backend().to_string()
}

#[test]
fn layout_follows_the_driver() {
    let generic: Vec<u16> = (0x130..=0x13d).collect();
    let playstation: Vec<u16> = DUALSENSE_PLAYSTATION.buttons.iter().map(|b| b.0).collect();
    assert_eq!(detect_layout(0x054c, 0x0ce6, &generic).unwrap().name, DUALSENSE_GENERIC.name);
    assert_eq!(
        detect_layout(0x054c, 0x0ce6, &playstation).unwrap().name,
        DUALSENSE_PLAYSTATION.name
    );
    assert!(detect_layout(0x045e, 0x0b13, &generic).is_none());
}

#[test]
fn press_and_release() {
    let mut app = connected(dualsense());
    let cross = Control::Button(0x131);
    app.apply(Msg::Inputs(vec![Input::Button { code: 0x131, value: 1 }, Input::Report]));
    assert!(app.is_pressed(cross));
    app.apply(Msg::Inputs(vec![Input::Button { code: 0x131, value: 0 }, Input::Report]));
    assert!(!app.is_pressed(cross));
    assert!(app.seen.contains(&cross));
    assert!(app.history[0].text.starts_with("Cross"));
    assert!(app.history[0].text.ends_with("up"));
    app.reset();
    assert!(app.seen.is_empty());
}

#[test]
fn dpad_rolls_from_left_to_right() {
    let mut app = connected(dualsense());
    app.apply(Msg::Inputs(vec![Input::Axis { code: 0x10, value: -1 }]));
    app.apply(Msg::Inputs(vec![Input::Axis { code: 0x10, value: 1 }]));
    assert!(app.is_pressed(Control::Hat { axis: 0x10, negative: false }));
    assert!(!app.is_pressed(Control::Hat { axis: 0x10, negative: true }));
    // connect, left down, left up, right down
    assert_eq!(app.history.len(), 4);
}

#[test]
fn everything_fits_in_80x24() {
    let mut app = connected(dualsense());
    app.apply(Msg::Inputs(vec![
        Input::Axis { code: 0, value: 255 },
        Input::Axis { code: 3, value: 255 },
        Input::Axis { code: 1, value: 255 },
    ]));
    let s = screen(&app);
    for want in ["Left", "Right", "L2", "R2", "+1.00 +1.00 (255,255) ", "Touchpad", "HATX+", "0/18", "hid-generic", "更新"] {
        assert!(s.contains(want), "{want} missing from\n{s}");
    }
}

#[test]
fn unknown_pad_shows_raw_codes() {
    let mut pad = dualsense();
    pad.layout = None;
    let s = screen(&connected(pad));
    assert!(s.contains("SOUTH") && s.contains("0x130") && s.contains("HAT0X"), "{s}");
}

#[test]
fn small_terminals_and_disconnects_do_not_panic() {
    let mut app = connected(dualsense());
    for (w, h) in [(1, 1), (20, 5), (50, 12), (300, 100)] {
        let mut t = Terminal::new(TestBackend::new(w, h)).unwrap();
        t.draw(|f| ui::draw(f, &app)).unwrap();
    }
    app.apply(Msg::Disconnected("No such device".into()));
    app.apply(Msg::Inputs(vec![Input::Button { code: 0x131, value: 1 }]));
    assert!(screen(&app).contains("No such device"));
}

#[test]
fn raw_lines_name_the_control() {
    let pad = dualsense();
    let line = raw_line(&pad, Input::Button { code: 0x130, value: 1 }).unwrap();
    assert!(line.contains("0x130") && line.ends_with("Square"), "{line}");
    let line = raw_line(&pad, Input::Axis { code: 5, value: 9 }).unwrap();
    assert!(line.contains("ABS_RZ") && line.ends_with("Right Y"), "{line}");
}
