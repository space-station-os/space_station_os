"""Optional local Playwright smoke test against a completed T6 A,B pair."""
import argparse
from pathlib import Path

from playwright.sync_api import sync_playwright


def exercise(page, html, folder):
    errors = []
    page.on("pageerror", lambda error: errors.append(str(error)))
    page.goto(html.resolve().as_uri())
    if folder:
        page.locator("#folder").set_input_files(str(folder.resolve()))
    page.locator("main").wait_for(state="visible", timeout=60000)
    assert "T6" in page.locator("#status").inner_text()
    assert "14.56 K" in page.locator("#change").inner_text()
    assert "0.686 pp" in page.locator("#change").inner_text()

    def seek(k):
        page.eval_on_selector("#seek", """(e,k)=>{
            e.value=k; e.dispatchEvent(new Event("input"));
        }""", k)
        assert page.locator("main").is_visible(), page.locator("#status").inner_text()

    for mode in ("config", "mass", "gnc", "light", "thermal", "eps"):
        page.locator(f'[data-mode="{mode}"]').click()
        seek(0)
        if mode == "light":
            assert "Blocked" in page.locator(".stats").first.inner_text()
            assert "1000.00" in page.locator(".stats").last.inner_text()
        for k in (1, 3000, 33082, 33083, 54345, 54346, 58286):
            seek(k)
            text = page.locator(".flag").first.inner_text()
            assert ("EARTH ECLIPSE" in text) == (33083 <= k <= 54345)
        assert "FINAL STATE" in text
    seek(0)
    for camera in ("lvlh", "body", "free", "eci"):
        page.select_option("#camera", camera)
    for metric in page.locator("#metric option").all():
        page.select_option("#metric", metric.get_attribute("value"))
    page.locator("#trend").click()
    k = int(page.locator("#seek").input_value())
    assert 1000 < k < 50000
    page.locator("#play").click()
    page.wait_for_function("k => +document.getElementById('seek').value > k", arg=k)
    page.locator("#play").click()
    assert not errors, errors
    print("T6 viewer checks passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("html", type=Path)
    parser.add_argument("--folder", type=Path, help="Skip for an embedded T6 replay")
    parser.add_argument("--chromium", help="Optional system Chromium executable")
    args = parser.parse_args()
    with sync_playwright() as p:
        browser = p.chromium.launch(executable_path=args.chromium)
        try:
            exercise(browser.new_page(), args.html, args.folder)
        finally:
            browser.close()
