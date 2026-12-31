#!/usr/bin/env python3
"""Replay one logged flight in 3D, in the browser. Standard library only.

    python3 tools/view.py                      the newest log in build/logs/
    python3 tools/view.py build/logs/a.csv     that log
    python3 tools/view.py --save               only write the page, do not serve it

The page is one self-contained file next to the log, so it can also be copied
elsewhere and opened directly. `make view T=wind C=mine` flies first, then replays.
"""
import argparse
import csv
import html
import http.server
import json
import os
import pathlib
import sys
import webbrowser

TEMPLATE = pathlib.Path(__file__).with_name("view.html")


def load(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    if len(rows) < 2:
        sys.exit(f"{path} has no flight in it")
    if "quat_w" not in rows[0]:
        sys.exit(f"{path} was made by an older build; fly again: make view T=test-name")
    return {name: [float(r[name]) for r in rows] for name in rows[0]}


def serve(page, first_port):
    class Handler(http.server.BaseHTTPRequestHandler):
        def do_GET(self):
            found = self.path.split("?")[0] == "/"
            body = page if found else b"not found"
            self.send_response(200 if found else 404)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    for port in range(first_port, first_port + 20):
        try:
            server = http.server.ThreadingHTTPServer(("127.0.0.1", port), Handler)
            break
        except OSError:
            continue        # taken, try the next one
    else:
        sys.exit("no free port; choose one with --port")

    url = f"http://localhost:{port}/"
    print(f"replay: {url}   (Ctrl+C to stop)", flush=True)
    if os.environ.get("BROWSER") or os.environ.get("DISPLAY"):
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print()


def main():
    parser = argparse.ArgumentParser(description="Replay a logged flight in 3D.")
    parser.add_argument("log", nargs="?", type=pathlib.Path, help="CSV log (default: the newest)")
    parser.add_argument("--save", action="store_true", help="write the page without serving it")
    parser.add_argument("--port", type=int, default=8000)
    args = parser.parse_args()

    path = args.log
    if path is None:
        logs = pathlib.Path("build/logs").glob("*.csv")
        path = max(logs, key=lambda p: p.stat().st_mtime, default=None)
        if path is None:
            sys.exit("no logs in build/logs/ yet; make one with: make view T=test-name")
    elif not path.is_file():
        sys.exit(f"no such file: {path}")

    test, _, controller = path.stem.partition("__")
    data = json.dumps({"test": test, "controller": controller, "log": load(path)})
    page = (TEMPLATE.read_text(encoding="utf-8")
            .replace("@TITLE@", html.escape(path.stem))
            .replace("@DATA@", data.replace("<", "\\u003c")))
    out = path.with_name(path.stem + ".view.html")
    out.write_text(page, encoding="utf-8")
    print(f"saved:  {out}")
    if not args.save:
        serve(page.encode(), args.port)


if __name__ == "__main__":
    main()
