"""可选的桌面 Chrome 集成检查。在项目根目录执行

uv run --locked --with playwright --with imageio-ffmpeg tests/replay_export_smoke.py

默认用临时 CSV 生成独立回放，也可把已有 HTML 路径作为第一个参数传入。
"""
import subprocess
import sys
import tempfile
from pathlib import Path

import imageio_ffmpeg
from playwright.sync_api import sync_playwright


def main(folder: Path, html: Path | None) -> None:
    ffmpeg = imageio_ffmpeg.get_ffmpeg_exe()
    source = folder / "sample.mp4"
    log = folder / "sample.csv"
    log.write_text("event,ut_s,height_m\ncontrol,5,0\ncontrol,6,2\ncontrol,8,1\n", encoding="utf-8")
    if html is None:
        html = folder / "replay.html"
        subprocess.run(
            [sys.executable, "-m", "landing.replay", str(log), "-o", str(html)],
            cwd=Path(__file__).resolve().parents[1], check=True,
        )
    subprocess.run([
        ffmpeg, "-loglevel", "error", "-f", "lavfi", "-i", "testsrc2=s=640x360:r=30:duration=4",
        "-f", "lavfi", "-i", "sine=frequency=600:duration=4", "-c:v", "libx264", "-c:a", "aac", str(source),
    ], check=True)
    with sync_playwright() as pw:
        browser = pw.chromium.launch(channel="chrome", headless=True)
        page = browser.new_page(accept_downloads=True)
        failures = []
        page.on("pageerror", lambda error: failures.append(str(error)))
        page.goto(html.resolve().as_uri())
        page.set_input_files("#csv-files", log)
        page.wait_for_function("document.title.endsWith('sample.csv')")
        page.click("#sync summary")
        page.set_input_files("#file", source)
        page.wait_for_function("!document.getElementById('align').disabled")
        for t, pos in [(0, .5), (1, 1.5), (3, 2.5)]:
            page.evaluate("""([t,pos])=>{
              const slider=document.getElementById('sample');
              slider.value=t;
              slider.dispatchEvent(new Event('input'));
              document.getElementById('film').currentTime=pos;
            }""", [t, pos])
            page.wait_for_function("!document.getElementById('film').seeking")
            page.click("#align")
        # 无界面浏览器跳过系统保存对话框。记录实际合成每帧时显示的日志时钟。
        page.evaluate("""() => {
          window.showSaveFilePicker=undefined;
          window.clocks=[];
          const original=window.exportReplayVideo;
          window.exportReplayVideo=opts=>original({...opts,renderPanel:t=>{
            opts.renderPanel(t);
            clocks.push(document.getElementById('elapsed').textContent);
          }});
        }""")
        with page.expect_download() as downloaded:
            page.click("#export-video")
            page.wait_for_function("!document.getElementById('export-dialog').open")
            message = page.inner_text("#export-info")
            assert "MP4" in message, message
        dest = folder / "output.mp4"
        downloaded.value.save_as(dest)
        clocks = page.evaluate("clocks")
        assert len(clocks) == 180
        assert clocks[0] == "T+ 00:00.00" and clocks[60] == "T+ 00:01.00"
        assert clocks[90] == "T+ 00:02.00" and clocks[-1] == "T+ 00:03.00"
        assert not failures, failures
        browser.close()
    probe = subprocess.run(
        [ffmpeg, "-hide_banner", "-i", str(dest), "-f", "null", "-"],
        capture_output=True, check=True, encoding="utf-8", errors="replace",
    ).stderr
    assert all(term in probe for term in ("Video: h264", "1920x1080", "60 fps", "Audio: aac")), probe
    print("MP4 export OK: 1080p60, H.264 + AAC, 180 frames, three sync points")


if __name__ == "__main__":
    report = Path(sys.argv[1]) if len(sys.argv) > 1 else None
    with tempfile.TemporaryDirectory() as tmp:
        main(Path(tmp), report)
