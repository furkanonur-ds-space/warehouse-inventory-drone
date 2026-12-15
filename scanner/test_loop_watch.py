"""
Check that a stalled event loop is reported, with where the main thread was.

No simulator, no flight. The loop is stalled on purpose by sleeping in it.
"""
import asyncio
import contextlib
import io
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scanner as s


def stall_here():
    time.sleep(0.8)          # blocks the loop, as the flights' stall did


async def main():
    asyncio.create_task(s.tick_loop())
    threading.Thread(target=s.watch_loop, args=(threading.get_ident(),),
                     daemon=True).start()
    await asyncio.sleep(0.3)
    calm = s.loop_tick["stalls"]
    stall_here()
    await asyncio.sleep(0.3)
    return calm, s.loop_tick["stalls"]


out = io.StringIO()
with contextlib.redirect_stdout(out):
    calm, after = asyncio.run(main())
text = out.getvalue()
ok = calm == 0 and after == 1 and "stall_here" in text
print("  quiet loop reports nothing      ", "ok" if calm == 0 else "FAILED")
print("  one stall reported once         ", "ok" if after == 1 else f"FAILED ({after})")
print("  report names the blocking call  ", "ok" if "stall_here" in text else "FAILED")
print("all checks passed" if ok else "FAILED")
sys.exit(0 if ok else 1)
