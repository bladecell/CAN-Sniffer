#!/usr/bin/env python3
"""On-device check of OBD-6: add, edit and remove a PID at runtime, save, reload, and restore the active path.

Usage: tools/check-pid-persistence.py [host]      (default can-sniffer.local, no auth)
Works from any active pid_def_path (GET /obd2): /defaults (read-only), /userdata or /sdcard.
From a read-only path the first save must save-as /userdata/<stem>.json (saved_as true) and repoint the active path;
from a writable path it must write in place (saved_as false). Then it reloads from the active path, removes the test
PID, saves again, and POSTs /pid_def/load with the original path so the original file is active again.
Cleanup limits: no API deletes /userdata files, so a save-as copy stays on the device (its path is printed; it holds the
original PID set again after cleanup). An /sdcard file is restored byte-identical. No clear_dtc, no SD format, no polling.
"""
import json
import sys
import urllib.error
import urllib.request

HOST = sys.argv[1] if len(sys.argv) > 1 else "can-sniffer.local"
BASE = f"http://{HOST}/api/v1"
TEST_PID = 9999


def call(method, path, body=None, raw=False, ctype="application/json"):
    data = body if raw else (None if body is None else json.dumps(body).encode())
    req = urllib.request.Request(BASE + path, data=data, method=method, headers={"Content-Type": ctype})
    try:
        with urllib.request.urlopen(req, timeout=10) as r:
            return r.status, r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.read()


def jget(path):
    status, body = call("GET", path)
    assert status == 200, f"GET {path} -> {status} {body[:200]}"
    return json.loads(body)


def to_request_format(d):
    """GET /pid_def names -> PUT /pid_def names (docs/api.md, PIDDef)."""
    return {"id": d["id"], "mode": d["mode"], "pid": d["pid"], "length": d["length"], "name": d["name"],
            "unit": d["unit"], "desc": d["description"], "formula": d["formula"], "minV": d["minValue"],
            "maxV": d["maxValue"], "priority": d["priority"], "interval": d["update_interval_ms"],
            "color": d["color"], "icon": d["icon"]}


def check(cond, msg):
    print(("PASS " if cond else "FAIL ") + msg)
    if not cond:
        raise SystemExit(1)


def active_path():
    return jget("/obd2")["pid_def_path"]


def main():
    original_path = active_path()
    read_only = original_path.startswith("/defaults/")
    print(f"active pid_def_path: {original_path} ({'read-only' if read_only else 'writable'})")
    sd_rel = original_path[len("/sdcard/"):] if original_path.startswith("/sdcard/") else None
    sd_backup = None
    if sd_rel:
        status, sd_backup = call("GET", f"/sd_card/file/{sd_rel}?download=true")
        check(status == 200 and len(sd_backup) > 0, f"backup of {original_path}: {len(sd_backup)} bytes")
    original = jget("/pid_def")["data"]
    check(not any(d["pid"] == TEST_PID for d in original), f"test PID {TEST_PID} is free")
    copy_path = None
    try:
        # add
        entry = {"id": 2015, "mode": 34, "pid": TEST_PID, "length": 3, "name": "ZZ_PERSIST_TEST", "unit": "x",
                 "desc": "persistence check", "formula": "A", "minV": 0, "maxV": 255, "priority": 3, "interval": 0,
                 "color": 255, "icon": "bolt"}
        status, body = call("POST", "/pid_def", [entry])
        check(status == 200 and TEST_PID in json.loads(body)["added"], "add via POST /pid_def")
        # edit (PUT replaces the whole set)
        current = [to_request_format(d) for d in jget("/pid_def")["data"]]
        for d in current:
            if d["pid"] == TEST_PID:
                d["name"], d["formula"] = "ZZ_PERSIST_TEST_EDIT", "A+1"
        status, body = call("PUT", "/pid_def", current)
        check(status == 204, f"edit via PUT /pid_def (status {status} {body[:100]})")
        # save: save-as from read-only, in place otherwise
        status, body = call("POST", "/pid_def/save")
        check(status == 200, f"POST /pid_def/save (status {status} {body[:200]})")
        res = json.loads(body)
        saved_path = res["pid_def_path"]
        if read_only:
            check(res["saved_as"] is True and saved_path.startswith("/userdata/") and saved_path.endswith(".json"),
                  f"save-as from read-only wrote {saved_path}")
            copy_path = saved_path
            check(active_path() == saved_path, "active pid_def_path now names the /userdata copy")
        else:
            check(res["saved_as"] is False and saved_path == original_path, f"saved in place at {saved_path}")
            check(active_path() == original_path, "active pid_def_path unchanged")
        files = {f["path"]: f for f in jget("/pid_files")["files"]}
        check(saved_path in files and not files[saved_path]["read_only"], "GET /pid_files lists the saved file as writable")
        # reload from the active path and check the edit survived
        status, body = call("POST", "/pid_def/load")
        check(status == 200 and json.loads(body)["pid_def_path"] == saved_path, "POST /pid_def/load (active path)")
        reloaded = {d["pid"]: d for d in jget("/pid_def")["data"]}
        check(TEST_PID in reloaded and reloaded[TEST_PID]["name"] == "ZZ_PERSIST_TEST_EDIT"
              and reloaded[TEST_PID]["formula"] == "A+1", "edit survived the reload")
        check(len(reloaded) == len(original) + 1, f"{len(reloaded)} PIDs after reload (original {len(original)} + 1)")
        # remove, save, reload
        status, _ = call("DELETE", f"/pid_def/{TEST_PID}")
        check(status == 204, "remove via DELETE /pid_def/<pid>")
        status, _ = call("POST", "/pid_def/save")
        check(status == 200, "POST /pid_def/save after remove")
        call("POST", "/pid_def/load")
        check(all(d["pid"] != TEST_PID for d in jget("/pid_def")["data"]), "removal survived the reload")
    finally:
        if sd_rel and sd_backup is not None:
            status, _ = call("PUT", f"/sd_card/file/{sd_rel}", sd_backup, raw=True, ctype="application/octet-stream")
            print(f"restore upload of {original_path} -> {status}")
        status, _ = call("POST", "/pid_def/load", {"pid_def_path": original_path})
        print(f"restore active path via POST /pid_def/load {original_path} -> {status}")
    check(active_path() == original_path, f"active pid_def_path restored to {original_path}")
    after = jget("/pid_def")["data"]
    check(after == original, f"GET /pid_def equals the original ({len(after)} PIDs)")
    if sd_rel:
        status, after_file = call("GET", f"/sd_card/file/{sd_rel}?download=true")
        check(after_file == sd_backup, "restored /sdcard file is byte-identical")
    if copy_path:
        print(f"NOTE {copy_path} was created by save-as and remains on the device (no API deletes /userdata files)")
    print("OBD-6 persistence check passed")


if __name__ == "__main__":
    main()
