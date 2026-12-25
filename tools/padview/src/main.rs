mod app;
mod pad;
#[cfg(test)]
mod tests;
mod ui;

use std::{
    env, io,
    io::Write,
    path::PathBuf,
    process::ExitCode,
    sync::mpsc::{self, Receiver},
    thread,
    time::{Duration, Instant},
};

use ratatui::crossterm::event::{self, Event, KeyCode, KeyModifiers};

use app::App;
use pad::Msg;

const FRAME: Duration = Duration::from_millis(33);

const HELP: &str = "\
padview - ターミナルでゲームパッドの入力をリアルタイム表示します

使い方: padview [オプション]
  -d, --device PATH  使うデバイスを指定 (例: /dev/input/event5)
  -l, --list         見つかったゲームパッドを一覧表示して終了
  -r, --raw          画面を使わず、入力を1行ずつ出力 (Ctrl-Cで終了)
  -h, --help         このヘルプ
";

enum Mode {
    Screen,
    Raw,
    List,
}

fn main() -> ExitCode {
    let mut mode = Mode::Screen;
    let mut device = None;
    let mut args = env::args_os().skip(1);
    while let Some(arg) = args.next() {
        match arg.to_str() {
            Some("-h" | "--help") => {
                print!("{HELP}");
                return ExitCode::SUCCESS;
            }
            Some("-l" | "--list") => mode = Mode::List,
            Some("-r" | "--raw") => mode = Mode::Raw,
            Some("-d" | "--device") => match args.next() {
                Some(path) => device = Some(PathBuf::from(path)),
                None => return usage("--device にはパスが必要です"),
            },
            _ => return usage(&format!("不明な引数: {}", arg.to_string_lossy())),
        }
    }

    let result = match mode {
        Mode::List => return list(),
        Mode::Raw => raw(start(device)),
        Mode::Screen => {
            let rx = start(device);
            // init() also restores the terminal if the program panics.
            let mut terminal = ratatui::init();
            let result = screen(&mut terminal, rx);
            ratatui::restore();
            result
        }
    };
    match result {
        // e.g. `padview --raw | head`
        Err(e) if e.kind() != io::ErrorKind::BrokenPipe => {
            eprintln!("padview: {e}");
            ExitCode::FAILURE
        }
        _ => ExitCode::SUCCESS,
    }
}

fn usage(message: &str) -> ExitCode {
    eprintln!("{message}\n\n{HELP}");
    ExitCode::from(2)
}

fn start(device: Option<PathBuf>) -> Receiver<Msg> {
    let (tx, rx) = mpsc::channel();
    thread::spawn(move || pad::run(device, tx));
    rx
}

fn list() -> ExitCode {
    let found = pad::scan();
    for (path, dev) in &found.pads {
        let id = dev.input_id();
        println!(
            "{}  {:04x}:{:04x}  {}",
            path.display(),
            id.vendor(),
            id.product(),
            dev.name().unwrap_or("(no name)")
        );
    }
    if found.denied > 0 {
        eprintln!("{}", pad::DENIED_HINT);
    }
    if found.pads.is_empty() {
        eprintln!("ゲームパッドは見つかりませんでした。");
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}

fn raw(rx: Receiver<Msg>) -> io::Result<()> {
    let started = Instant::now();
    let mut out = io::stdout().lock();
    let mut current = None;
    let mut last_hint = String::new();
    for msg in rx {
        let at = started.elapsed().as_secs_f64();
        match msg {
            Msg::Waiting(hint) => {
                if hint != last_hint {
                    eprintln!("{hint}");
                    last_hint = hint;
                }
            }
            Msg::Connected(pad) => {
                let layout = pad.layout.map_or("配置不明", |l| l.name);
                writeln!(out, "{at:9.3} 接続 {} {} [{layout}]", pad.path.display(), pad.name)?;
                current = Some(pad);
            }
            Msg::Disconnected(reason) => {
                writeln!(out, "{at:9.3} 切断 {reason}")?;
                current = None;
                last_hint.clear();
            }
            Msg::Inputs(inputs) => {
                let Some(pad) = &current else { continue };
                for line in inputs.into_iter().filter_map(|i| app::raw_line(pad, i)) {
                    writeln!(out, "{at:9.3} {line}")?;
                }
            }
        }
        out.flush()?;
    }
    Ok(())
}

fn screen(terminal: &mut ratatui::DefaultTerminal, rx: Receiver<Msg>) -> io::Result<()> {
    let mut app = App::new();
    let mut dirty = true;
    loop {
        if dirty {
            terminal.draw(|f| ui::draw(f, &app))?;
            dirty = false;
        }
        // Waiting for a key also paces the drawing, so SSH is not flooded.
        let frame_end = Instant::now() + FRAME;
        while event::poll(frame_end.saturating_duration_since(Instant::now()))? {
            match event::read()? {
                Event::Key(key) => match key.code {
                    KeyCode::Char('q') | KeyCode::Esc => return Ok(()),
                    KeyCode::Char('c') if key.modifiers.contains(KeyModifiers::CONTROL) => {
                        return Ok(())
                    }
                    KeyCode::Char('r') => {
                        app.reset();
                        dirty = true;
                    }
                    _ => {}
                },
                Event::Resize(..) => dirty = true,
                _ => {}
            }
        }
        for msg in rx.try_iter() {
            dirty |= app.apply(msg);
        }
        dirty |= app.tick();
    }
}
