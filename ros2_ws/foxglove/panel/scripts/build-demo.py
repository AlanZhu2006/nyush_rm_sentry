"""Wrap the built panel bundle in a standalone offline demo."""

import argparse
from pathlib import Path
import re


def main() -> None:
    panel = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", nargs="?", type=Path,
                        default=panel / "nyush-sentry-console-demo.html")
    args = parser.parse_args()

    bundle = (panel / "dist" / "extension.js").read_text(encoding="utf-8")
    bundle = re.sub(r"</script", r"<\\/script", bundle, flags=re.IGNORECASE)
    header = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; img-src data:">
<title>NYUSH Sentry · Offline Console Demo</title>
<style>
  html,body,#console{width:100%;height:100%;margin:0}
  body{background:#edf2f5;overflow:hidden}
</style>
</head>
<body>
<div id="console"></div>
<script>const module = { exports: {} };</script>
<script>
"""
    footer = """
</script>
<script>module.exports.mountOfflineDemo(document.getElementById("console"));</script>
</body>
</html>
"""
    args.output.write_text(header + bundle + footer, encoding="utf-8")


if __name__ == "__main__":
    main()
