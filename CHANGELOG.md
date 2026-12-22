# Changelog

## Unreleased

- Removed `LaserPreview.tox`. LaserController has the same preview and opens no network connection in **Preview only** mode.

## 0.8.1-rc.2

First public release.

- Output now resumes after TouchDesigner freezes for less than 5 seconds. Before, a freeze of about half a second ended the session with "Reply timeout".
- A laser that stops answering still ends the session after half a second.
