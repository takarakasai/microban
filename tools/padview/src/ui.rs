//! Drawing. Fits an 80x24 terminal.
//!
//! Symbols such as a filled circle or the PlayStation shapes are avoided: many
//! terminals set up for Japanese draw them two columns wide, which breaks the frame.

use ratatui::{
    layout::{Constraint, Layout as Split, Rect},
    style::{Color, Modifier, Style},
    text::{Line, Span},
    widgets::{Block, Paragraph, Wrap},
    Frame,
};

use crate::{
    app::App,
    pad::{axis_name, Axis, Layout, Pad},
};

const DIM: Style = Style::new().fg(Color::DarkGray);
const CELL: usize = 16;

pub fn draw(f: &mut Frame, app: &App) {
    let [head, body, foot] =
        Split::vertical([Constraint::Length(2), Constraint::Min(0), Constraint::Length(1)])
            .areas(f.area());
    f.render_widget(
        Paragraph::new(" q: 終了   r: 履歴と確認済みの印を消す   緑=確認済み").style(DIM),
        foot,
    );

    let [left, right] =
        Split::horizontal([Constraint::Length(50), Constraint::Min(0)]).areas(body);
    history(f, right, app);

    let Some(pad) = &app.pad else {
        f.render_widget(
            Paragraph::new(" padview   未接続").style(Style::new().fg(Color::Yellow)),
            head,
        );
        f.render_widget(
            Paragraph::new(app.message.as_str())
                .wrap(Wrap { trim: true })
                .block(Block::bordered().title(" 待機中 ")),
            left,
        );
        return;
    };

    header(f, head, app, pad);
    let controls = app.controls();
    let rows = controls.len().div_ceil(3) as u16;
    let [top, buttons_area, _] = Split::vertical([
        Constraint::Length(13),
        Constraint::Length(rows + 2),
        Constraint::Min(0),
    ])
    .areas(left);
    match pad.layout {
        Some(layout) => sticks(f, top, pad, layout),
        None => all_axes(f, top, pad),
    }
    buttons(f, buttons_area, app);
}

fn header(f: &mut Frame, area: Rect, app: &App, pad: &Pad) {
    let layout = pad.layout.map_or("配置不明: 生のコードで表示", |l| l.name);
    let lines = vec![
        Line::from(vec![
            Span::styled(" 接続中 ", Style::new().fg(Color::Black).bg(Color::Green)),
            Span::raw(format!(" {}", pad.name)),
        ]),
        Line::styled(
            format!(
                " {}  {} {:04x}:{:04x}  {}  {:>4} 更新/秒",
                pad.path.display(),
                pad.bus,
                pad.vendor,
                pad.product,
                layout,
                app.reports_per_sec
            ),
            DIM,
        ),
    ];
    f.render_widget(Paragraph::new(lines), area);
}

fn axis(pad: &Pad, code: u16) -> Option<&Axis> {
    pad.axes.iter().find(|a| a.code == code)
}

fn sticks(f: &mut Frame, area: Rect, pad: &Pad, layout: &Layout) {
    let [top, bottom] = Split::vertical([Constraint::Length(9), Constraint::Length(4)]).areas(area);
    let [l, r] = Split::horizontal([Constraint::Length(25); 2]).areas(top);
    stick(f, l, "Left", pad, layout.left);
    stick(f, r, "Right", pad, layout.right);

    let lines: Vec<Line> = [("L2", layout.l2), ("R2", layout.r2)]
        .into_iter()
        .filter_map(|(name, code)| Some(bar(name, axis(pad, code)?, false)))
        .collect();
    f.render_widget(Paragraph::new(lines).block(Block::bordered().title(" Triggers ")), bottom);
}

fn stick(f: &mut Frame, area: Rect, name: &str, pad: &Pad, codes: (u16, u16)) {
    let (Some(x), Some(y)) = (axis(pad, codes.0), axis(pad, codes.1)) else { return };
    let block = Block::bordered()
        .title(format!(" {name} "))
        .title_bottom(format!(
            " {:+.2} {:+.2} ({},{}) ",
            x.centered(),
            y.centered(),
            x.value,
            y.value
        ));
    let inner = block.inner(area);
    f.render_widget(block, area);
    if inner.is_empty() {
        return;
    }
    let buf = f.buffer_mut();
    let (cx, cy) = (inner.x + inner.width / 2, inner.y + inner.height / 2);
    for i in 0..inner.width {
        buf[(inner.x + i, cy)].set_char('-').set_style(DIM);
    }
    for i in 0..inner.height {
        buf[(cx, inner.y + i)].set_char('|').set_style(DIM);
    }
    buf[(cx, cy)].set_char('+');
    let px = inner.x + ((inner.width - 1) as f64 * x.unit()).round() as u16;
    let py = inner.y + ((inner.height - 1) as f64 * y.unit()).round() as u16;
    buf[(px, py)]
        .set_char('O')
        .set_style(Style::new().fg(Color::Black).bg(Color::Cyan).add_modifier(Modifier::BOLD));
}

fn bar(name: &str, a: &Axis, centered: bool) -> Line<'static> {
    const WIDTH: usize = 24;
    let filled = (a.unit() * WIDTH as f64).round() as usize;
    let number = if centered { a.centered() } else { a.unit() };
    Line::from(vec![
        Span::raw(format!("{name:<7}")),
        Span::styled(" ".repeat(filled), Style::new().bg(Color::Cyan)),
        Span::styled(".".repeat(WIDTH - filled), DIM),
        Span::raw(format!(" {number:+.2} {:>6}", a.value)),
    ])
}

fn all_axes(f: &mut Frame, area: Rect, pad: &Pad) {
    let lines: Vec<Line> = pad
        .axes
        .iter()
        .map(|a| bar(axis_name(a.code).trim_start_matches("ABS_"), a, true))
        .collect();
    f.render_widget(Paragraph::new(lines).block(Block::bordered().title(" Axes ")), area);
}

fn buttons(f: &mut Frame, area: Rect, app: &App) {
    let controls = app.controls();
    let done = controls.iter().filter(|(c, _)| app.seen.contains(c)).count();
    let lines: Vec<Line> = controls
        .chunks(3)
        .map(|row| {
            Line::from_iter(row.iter().map(|(control, name)| {
                let style = if app.is_pressed(*control) {
                    Style::new().fg(Color::Black).bg(Color::Yellow).add_modifier(Modifier::BOLD)
                } else if app.seen.contains(control) {
                    Style::new().fg(Color::Green)
                } else {
                    Style::new()
                };
                let text = format!("{name:<9.9}{:<6}", control.code_text());
                Span::styled(format!("{text:<CELL$}"), style)
            }))
        })
        .collect();
    let title = format!(" Buttons  確認済み {done}/{} ", controls.len());
    f.render_widget(Paragraph::new(lines).block(Block::bordered().title(title)), area);
}

fn history(f: &mut Frame, area: Rect, app: &App) {
    let lines: Vec<Line> = app
        .history
        .iter()
        .take(area.height as usize)
        .map(|e| {
            let style = if e.down { Style::new() } else { DIM };
            Line::styled(format!("{:>7.2} {}", e.at.as_secs_f64(), e.text), style)
        })
        .collect();
    f.render_widget(Paragraph::new(lines).block(Block::bordered().title(" 履歴 (秒) ")), area);
}
