"""Pack the workspace into explore_ws_ros1.tar.gz for the Ubuntu machine.

    python tools/make_package.py

Scripts get mode 0755 inside the archive (Windows has no exec bit).
On Ubuntu: tar xzf explore_ws_ros1.tar.gz, then follow explore_ws/交接文档.md
"""
import os
import tarfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "explore_ws_ros1.tar.gz")
SKIP_DIRS = {"__pycache__", ".pytest_cache", "build", "devel", "demo_out"}
SKIP_FILES = {"prof.out", "pp.out", "bench.log", "deadline.log",
              "deadline2.log", "explore_ws_ros1.tar.gz"}


def main():
    n = 0
    with tarfile.open(OUT, "w:gz") as tar:
        for d, dirs, files in os.walk(ROOT):
            dirs[:] = sorted(x for x in dirs if x not in SKIP_DIRS)
            for f in sorted(files):
                if f in SKIP_FILES:
                    continue
                path = os.path.join(d, f)
                rel = os.path.relpath(path, ROOT).replace(os.sep, "/")
                info = tar.gettarinfo(path, "explore_ws/" + rel)
                exe = f.endswith(".sh") or "/scripts/" in "/" + rel
                info.mode = 0o755 if exe else 0o644
                info.uid = info.gid = 1000
                info.uname = info.gname = ""
                with open(path, "rb") as fh:
                    tar.addfile(info, fh)
                n += 1
    print("%d files -> %s (%.0f kB)" % (n, OUT, os.path.getsize(OUT) / 1024.0))


if __name__ == "__main__":
    main()
