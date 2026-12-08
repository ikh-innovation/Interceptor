#!/usr/bin/env python3
"""The phone page in a headless browser against a fake /state: the Seeker screen
(video, tiles, Detection, MISSIONS, Geofence, ABORT), the menu, the control lease
and the connection-lost cover. Run: cd src/tests && python3 test_ui_browser.py"""
import json
import os
import re
import shutil
import sys
import tempfile
import threading
import time
from browser_support import available, launch
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, unquote

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PAGE = open(os.path.join(HERE, "mission_ui.html"), "rb").read()
TEXT = PAGE.decode("utf-8")
SCRIPT = TEXT.split("<script>")[1].split("</script>")[0]
FAILED, PASSED = [], []


def check(label, ok, detail=""):
    (PASSED if ok else FAILED).append(label)
    if not ok:
        print("FAIL", label, ("· " + detail) if detail else "")


sys.path.insert(0, HERE)
import seeker_missions as SM  # noqa: E402  (stdlib only: the real mission catalog and limits)

# ---- The page itself: nothing of the removed features is left -----------------------
check("no PIN anywhere: no PIN box on the page", b"pin_in" not in PAGE and b"PIN" not in PAGE)
check("the whole page is in English (no Greek letters)",
      not any(0x370 <= ord(ch) <= 0x3ff or 0x1f00 <= ord(ch) <= 0x1fff for ch in TEXT))
check("no vibration anywhere in the page", b"vibrate" not in PAGE)
check("Test mode removed from the phone app", b'id="t_test"' not in PAGE and b"/sim" not in PAGE)
GONE_WORDS = re.findall(r"wasp|safedown|asterix|\bSEEK\b|engage|\brfd\b|testmode|testtarget|flightmode", TEXT, re.I)
check("no WASP, SAFEDOWN, ASTERIX, SEEK, ENGAGE, RFD, test mode or flight mode left in the page", not GONE_WORDS,
      str(sorted(set(GONE_WORDS))))
GONE_CMDS = re.findall(r'"(?:hold|release|step|engage|lvl|lock|auto|autoen|autop|autoreset|waspen|waspp|mount|'
                       r'flightmode|idles|testmode|testtarget|arm|safedown)=|msn=(?:cue|offer):|start:SEEK', SCRIPT)
check("the page never sends a command the app no longer has", not GONE_CMDS, str(GONE_CMDS))
GONE_KEYS = re.findall(r"\bm\.(?:levels|speeds|ceiling_m|push_s|blending|ai_steering|engaged|locked|lock_\w+|auto\w*|"
                       r"level_defaults|ai_now|line_deg|hold|handover|idle\w*|safedown|wasp_\w+|test_\w+|arm_settle_s|"
                       r"arming|armed_s)\b|\b(?:sk|seek)\.(?:cue|seek)\b|\brun\.(?:cue|offer|seek|cam)\b", SCRIPT)
check("the page reads none of the state keys the app no longer sends", not GONE_KEYS, str(GONE_KEYS))

if not available():
    print("SKIP: no Chrome, Chromium or Firefox for the browser part")
    if FAILED:
        sys.exit(1)
    sys.exit(0)

# ---- The fake app -------------------------------------------------------------------
LIM = {x["k"]: x["d"] for x in SM.LIMITS}
PAR = {m["id"]: {x["k"]: x["d"] for x in m["params"]} for m in SM.CATALOG}
FLY = next(m["id"] for m in SM.CATALOG if m["id"] not in SM.GROUND and m["id"] != "M6")
HOME = [37.9838, 23.7275]


def mission_card(m):
    i = m["id"]
    return dict(id=i, name=m["name"], short=m["short"], ground=i in SM.GROUND, fence=i == "M6",
                summary=SM.summary(i, PAR[i], LIM), profile=SM.profile(i, PAR[i], LIM),
                steps=SM.describe(i, PAR[i], LIM), params=[dict(x, v=PAR[i][x["k"]]) for x in m["params"]])


def make_run(i):
    m = SM.BY_ID[i]
    return dict(id=i, name=m["name"], state="RUNNING", why="", steps=SM.describe(i, PAR[i], LIM), step_i=1,
                step_s=3.2, elapsed_s=12.0, wait_next=False, abort="RTL", wait_restart=False, can_after=False,
                mode="GUIDED", armed=True, alt=9.8, target_alt=10.0, gs=0.4, vz=0.1, home_m=2, battery_v=16.1,
                battery_pct=88, fc_age=0.2, rc_ok=True, video_age=0.1, muted=False, throttle_low=False,
                checks=[dict(name="Pre-flight: GPS", ok=True, detail="14 sat")], events=[], csv="/tmp/run.csv",
                home=HOME, route=[], trail=[], line=None, fence_alert=False, side=[[0, 0], [0, 9.8]],
                profile=SM.profile(i, PAR[i], LIM), summary=SM.summary(i, PAR[i], LIM))


def fresh_state():
    return dict(
        state="SEARCH", layer=0, conf=0.62, target="DRONE", mode="TRACK", fps=28.0, detector="TensorRT", lat_ms=21,
        fc_mode="ALT_HOLD", armed=False, linked=True, steering=None, sky_gate=True, follower=True,
        follower_default=False, cam_fps=30, cam_default=30, cam_busy=False, cam_aspect=4 / 3, engine=640,
        engines=[640, 960], engine_default=640, engine_busy=False, cam_frame=[1640, 1232], cam_sensor=0,
        cam_capture="1640x1232 @ 30", cam_error="", video_stabilization=False, stabilization=False,
        preview_geometry=None, cam_hfov=62.2, cam_vfov=48.8, video_recording=False, logs=[], console_seq=2,
        tilt_deg=90.0, range_m=None, bank_deg=None,
        mission=dict(
            app="mission", gate_why="", phase="PILOT", phase_s=5.0, event="", event_age=None, min_conf=0.2,
            fence=dict(points=[], enabled=True, armed=False, inside=None, edge_m=None), camera_mount_deg=90,
            gps=dict(fix=3, sats=14, ok=True), compass_ok=True, position_ok=True, position=list(HOME), home=list(HOME),
            battery=dict(v=16.4, pct=92, low=14.0), jetson=dict(v=5.05, w=11.2), height_m=0.0, climb_mps=0.0,
            heading_deg=123, vibe=dict(x=9, y=8, z=14, clip=0), det_age_s=0.05, det_conf=0.62, target_fresh=True,
            target_az_deg=1.2, target_el_deg=-10.5, pwm={},
            seeker=dict(missions=[mission_card(m) for m in SM.CATALOG],
                        limits=[dict(x, v=LIM[x["k"]]) for x in SM.LIMITS], viewing=None, checks=[], ready=False,
                        ready_why="", sim=False, run=None, result=None, alert=None, restore_pending=False)))


ST = fresh_state()
CONSOLE = [[1, "12:00:00", "[SEEKER] ready"], [2, "12:00:01", "[FC] heartbeat"]]
CMDS, ALL_CMDS, REP = [], [], []
DEAD, CTL = {"on": False}, {"c": "you"}
ALLOWED = {"mode", "sky", "follow", "cam", "engine", "stabilization", "def", "fence", "msn", "abort"}
LOCK = threading.Lock()


def apply_cmd(q):
    """The bits of the backend the page needs to see react."""
    a = parse_qs(q, keep_blank_values=True)
    sk, refused = ST["mission"]["seeker"], ""
    if "msn" in a:
        v = a["msn"][0]
        if v.startswith("view:"):
            sk["viewing"] = v[5:] or None
            sk["checks"] = [dict(name="GPS", ok=True, blocking=True, detail="14 sat"),
                            dict(name="Pilot radio", ok=True, blocking=True, detail="")] if v[5:] else []
            sk["ready"] = bool(v[5:])
        elif v.startswith("start:"):
            sk["run"], sk["ready"] = make_run(v[6:]), False
            ST["armed"], ST["fc_mode"], ST["mission"]["phase"] = True, "GUIDED", "MISSION"
        elif v == "dismiss":
            sk["result"] = None
        elif v.startswith("alertok:"):
            sk["alert"] = None
    if "abort" in a:
        if sk["run"] is None:
            refused = "no mission is running"
        else:
            r = sk["run"]
            sk["result"] = dict(id=r["id"], name=r["name"], verdict="INCOMPLETE", why="aborted from the phone",
                                checks=r["checks"] + [dict(name="Reached 10 m", ok=False, detail="aborted")],
                                metrics={}, csv="/tmp/run.csv", duration_s=42.0, events=[])
            sk["run"], ST["armed"], ST["fc_mode"], ST["mission"]["phase"] = None, False, "RTL", "PILOT"
    if "fence" in a and a["fence"][0].startswith("set:"):
        ST["mission"]["fence"].update(points=json.loads(a["fence"][0][4:]), armed=True, inside=True, edge_m=120.0)
    return refused


def patch(o):
    """/patch?{"mission.seeker.run.wait_next": true, ...}"""
    for path, v in o.items():
        d, ks = ST, path.split(".")
        for k in ks[:-1]:
            d = d[k]
        d[ks[-1]] = v


VIS = ("var vis=function(s){var e=q(s);return !!e&&e.getClientRects().length>0&&W.getComputedStyle(e).display!=='none'};"
       "var shown=function(sel){return [].filter.call(d.querySelectorAll(sel),function(t){return t.getClientRects().length>0})};")
GONE_IDS = ["wasp_ui", "b_safedown", "b_arm", "s_main", "tile_ast", "pop_cue", "msn_offer", "cue_bubbles", "normal_pad",
            "b_lock", "b_eng", "dial", "ask", "modechange", "mount_flash", "pop_flight", "pop_test", "sh_speed", "tape",
            "hbox", "aim", "arc", "test_target", "test_prompt", "c_ast", "c_gps", "c_arm", "c_hdg", "c_bat", "c_det",
            "c_vib", "idle_seconds", "flightmodes", "autoparams", "mh_cue", "tool_flight"]

STEPS = [
    ("rep({step:'startup', inert:q('.app').inert, open:d.querySelectorAll('.pop.open, .sheet.open').length});", 300),
    ("fetch('/reset');", 200),
    (VIS + "var gone=" + json.dumps(GONE_IDS) + ".filter(function(id){return !!d.getElementById(id)});"
     "rep({step:'boot', mode:d.body.getAttribute('data-flight-mode'), phase:d.body.getAttribute('data-phase'), gone:gone,"
     " tiles:shown('.tile').map(function(t){return t.querySelector('.v').id}),"
     " tools:shown('#seeker_tools .sktool').map(function(t){return t.querySelector('.tl').textContent}),"
     " acts:shown('#seeker_actions .big').map(function(t){return t.id}),"
     " abortDis:q('#s_abort').disabled, abortSub:q('#s_abort_sub').textContent, fc:q('#c_mode').textContent,"
     " fccls:q('#c_mode').className, gps:q('#c_sgps').textContent, ai:q('#c_ai').textContent, aik:q('#c_ai_k').textContent,"
     " batt:q('#btxt').textContent, jet:q('#jtxt').textContent, badge:vis('#badge'), tgt:vis('#tgt'), hud:vis('#msn_hud'),"
     " menuTL:q('#t_menu').getBoundingClientRect().left<40 && q('#t_menu').getBoundingClientRect().top<60,"
     " bodyBg:W.getComputedStyle(d.body).backgroundColor, title:d.title, brand:q('.brand').textContent,"
     " vbW:q('#vbox').getBoundingClientRect().width, vbH:q('#vbox').getBoundingClientRect().height,"
     " abR:q('#s_abort').getBoundingClientRect().right, fence:q('#chip_sfence').textContent});", 200),
    # Detection: every setting sends its own command; the unsaved follower default saves.
    ("q('#seeker_tools .sktool').click();", 300),
    ("var o=q('#pop_det').classList.contains('open'); fetch('/reset').then(function(){"
     " q('[data-sky=off]').click(); q('[data-fol=off]').click(); q('[data-cam=\"60\"]').click();"
     " q('[data-engine=\"960\"]').click(); q('[data-stabilization=on]').click(); });"
     "rep({step:'det', open:o, unsaved:q('[data-save=\"det:follow\"]').classList.contains('on'),"
     " camUnsaved:q('[data-save=\"det:cam\"]').classList.contains('on'), skyOn:q('[data-sky=on]').classList.contains('on'),"
     " engOn:q('[data-engine=\"640\"]').classList.contains('on'), camNow:q('#cam_now').textContent});", 700),
    ("q('[data-save=\"det:follow\"]').click();", 500),
    ("cmds().then(function(c){rep({step:'det_cmds', cmds:c}); q('#pop_det [data-popclose]').click(); fetch('/reset');});", 300),
    # The menu: the logo, Detection, the fixed camera angle.
    ("q('#t_menu').click();", 300),
    ("rep({step:'menu', open:q('#sh_menu').classList.contains('open'), logo:!!q('#sh_menu .menu-logo'),"
     " entries:[].map.call(d.querySelectorAll('#sh_menu .cat b'),function(b){return b.textContent}),"
     " cards:d.querySelectorAll('.modecard').length, messages:!!q('#t_log'), cam:q('#menu_cam').textContent});"
     " q('#sh_menu .cat').click();", 300),
    ("rep({step:'menu_det', menu:q('#sh_menu').classList.contains('open'), det:q('#pop_det').classList.contains('open')});"
     " q('#pop_det [data-popclose]').click();", 200),
    # Geofence: a circle around the drone, saved.
    ("q('#seeker_tools [data-pop=pop_fence]').click();", 400),
    ("q('#fm_circle').click(); rep({step:'fence_draft', dis:q('#fm_save').disabled, txt:q('#fm_save').textContent,"
     " status:q('#fence_status').textContent}); q('#fm_save').click();", 600),
    ("cmds().then(function(c){rep({step:'fence_cmds', cmds:c, chip:q('#chip_sfence').textContent});"
     " q('#pop_fence [data-popclose]').click(); fetch('/reset');});", 300),
    # ABORT with no mission: nothing to stop.
    ("rep({step:'idle_abort', dis:q('#s_abort').disabled, sub:q('#s_abort_sub').textContent});", 100),
    # MISSIONS: the list, one mission, START, it runs on its own screen.
    ("q('#tool_missions').click();", 400),
    ("rep({step:'list', open:q('#sh_missions').classList.contains('open'),"
     " ids:[].map.call(d.querySelectorAll('#msn_list .msn-card .id'),function(e){return e.textContent}),"
     " limits:d.querySelectorAll('#msn_limits input').length});"
     " [].filter.call(d.querySelectorAll('#msn_list .msn-card'),function(b){return b.querySelector('.id').textContent==='" + FLY + "'})[0].click();", 300),
    ("until(function(){return !q('#mc_start').disabled},3000).then(function(){"
     " rep({step:'mission', open:q('#sh_mission').classList.contains('open'), title:q('#mc_title').textContent,"
     " start:q('#mc_start_t').textContent, ready:q('#mc_ready_t').textContent, dis:q('#mc_start').disabled});"
     " q('#mc_start').click(); });", 3200),
    ("until(function(){return !q('#mc_abort').hidden},3000).then(function(){"
     " rep({step:'running_here', open:q('#sh_mission').classList.contains('open'), startHidden:q('#mc_start').hidden,"
     " live:!q('#mc_now').hidden, now:q('#ml_step').textContent}); q('#mc_close').click(); });", 3200),
    (VIS + "until(function(){return vis('#msn_hud')},3000).then(function(){"
     " rep({step:'hud', hud:vis('#msn_hud'), tools:vis('#seeker_tools'), abortDis:q('#s_abort').disabled,"
     " abortSub:q('#s_abort_sub').textContent, badge:q('#badge').textContent, fc:q('#c_mode').textContent,"
     " fccls:q('#c_mode').className, name:q('#mh_name').textContent, warn:vis('#mh_warn'), next:vis('#mh_next'),"
     " abortVis:vis('#s_abort'), run:d.body.classList.contains('msn-run')});"
     " q('#seeker_tools [data-pop=pop_fence]').click(); });", 3200),
    ("q('#fm_circle').click(); rep({step:'fence_locked', dis:q('#fm_save').disabled, txt:q('#fm_save').textContent});"
     " q('#pop_fence [data-popclose]').click();"
     " fetch('/patch?'+encodeURIComponent(JSON.stringify({'mission.seeker.run.wait_next':true,"
     "'mission.seeker.run.throttle_low':true,'mission.seeker.run.can_after':true})));", 200),
    (VIS + "until(function(){return vis('#mh_next')},3000).then(function(){"
     " rep({step:'hud2', next:vis('#mh_next'), rtl:vis('#mh_rtl'), land:vis('#mh_land'), warn:vis('#mh_warn'),"
     " state:q('#mh_state').textContent}); return fetch('/reset'); }).then(function(){"
     " q('#mh_next').click(); q('#mh_rtl').click(); q('#mh_land').click(); });", 3500),
    ("cmds().then(function(c){rep({step:'hud_cmds', cmds:c}); return fetch('/reset'); }).then(function(){"
     " return fetch('/patch?'+encodeURIComponent(JSON.stringify({'mission.seeker.alert':"
     "{n:3, open:true, age_s:1, kind:'FENCE', text:'GEOFENCE: 4 m to the edge, flying home'}}))); });", 300),
    (VIS + "until(function(){return vis('#msn_alert')},3000).then(function(){"
     " rep({step:'alert', vis:vis('#msn_alert'), txt:q('#msn_alert_t').textContent}); q('#msn_alert_ok').click(); });", 3400),
    ("cmds().then(function(c){rep({step:'alert_cmds', cmds:c}); return fetch('/reset'); }).then(function(){"
     " pe(q('#s_abort'),'pointerdown'); });", 300),
    ("until(function(){return q('#sh_result').classList.contains('open')},3000).then(function(){"
     " return cmds(); }).then(function(c){ rep({step:'result', open:q('#sh_result').classList.contains('open'),"
     " verdict:q('#mr_verdict').textContent, cmds:c}); return fetch('/reset'); }).then(function(){ q('#mr_done').click(); });", 3500),
    (VIS + "until(function(){return !q('#sh_result').classList.contains('open') && vis('#seeker_tools')},3000).then(function(){"
     " return cmds(); }).then(function(c){ rep({step:'after', result:q('#sh_result').classList.contains('open'),"
     " hud:vis('#msn_hud'), tools:vis('#seeker_tools'), abortDis:q('#s_abort').disabled, abortSub:q('#s_abort_sub').textContent,"
     " cmds:c}); fetch('/ctl?other'); });", 3500),
    # The control lease: another phone has it.
    ("until(function(){return q('[data-sky=on]').disabled},3000).then(function(){"
     " rep({step:'lease', tools:[].every.call(d.querySelectorAll('#seeker_tools .sktool'),function(t){return t.disabled}),"
     " sky:q('[data-sky=on]').disabled, abortDis:q('#s_abort').disabled}); q('[data-save=\"det:follow\"]').click(); });", 3500),
    ("rep({step:'lease409', toast:q('#toast').textContent, on:q('#toast').classList.contains('on')}); fetch('/ctl?you');", 300),
    ("fetch('/dead?1');", 11500),
    ("rep({step:'dead', cover:q('#cover').classList.contains('on'), done:1});", 0),
]

HARNESS = ("""<!doctype html><html><body><iframe id=f src="/" width=390 height=844></iframe><script>
function rep(o){fetch('/report?'+encodeURIComponent(JSON.stringify(o)));}
var f=document.getElementById('f');
f.onload=function(){ var d=f.contentDocument, W=f.contentWindow, q=function(s){return d.querySelector(s)};
 W.addEventListener('error', function(e){ rep({step:'jserror', err:String(e.message)+' @'+e.lineno}); });
 function pe(el,t){ el.dispatchEvent(new W.PointerEvent(t,{bubbles:true,cancelable:true,pointerId:1,isPrimary:true})); }
 function cmds(){ return fetch('/cmds').then(function(r){return r.json()}); }
 function until(fn, ms){ return new Promise(function(res){ var t0=Date.now();
   (function t(){ var ok=false; try{ ok=fn(); }catch(e){} if(ok||Date.now()-t0>ms) res(ok); else setTimeout(t,50); })(); }); }
 var S=%s; var i=0;
 function go(){ if(i>=S.length) return; try{ eval(S[i][0]); }catch(e){ rep({step:'error',err:String(e),at:i}); }
   var w=S[i][1]; i++; setTimeout(go, w); }
 (function ready(){ if(d.body.getAttribute('data-phase')) go(); else setTimeout(ready, 50); })(); };
</script></body></html>""" % json.dumps(STEPS)).encode()


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _j(self, o, code=200):
        b = json.dumps(o).encode()
        self.send_response(code); self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b)

    def _raw(self, b):
        self.send_response(200); self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b)

    def do_GET(self):
        p, _, q = self.path.partition("?")
        if p == "/h": return self._raw(HARNESS)
        if p == "/": return self._raw(PAGE)
        if p == "/img/ikd-logo.svg":
            b = open(os.path.join(HERE, "img", "ikd-logo.svg"), "rb").read()
            self.send_response(200); self.send_header("Content-Type", "image/svg+xml")
            self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b); return
        if p == "/stream.mjpg": return self.send_error(404)
        if DEAD["on"] and p in ("/state", "/cmd", "/console"):
            time.sleep(4); return
        if p == "/state":
            with LOCK:
                return self._j(dict(ST, control=CTL["c"]))
        if p == "/cmd":
            q = "&".join(x for x in q.split("&") if not x.startswith("c="))
            with LOCK:
                CMDS.append(q); ALL_CMDS.append(q)
                if CTL["c"] == "other":
                    return self._j({"refused": "another phone has control"}, 409)
                refused = apply_cmd(q)
                return self._j(dict(ST, control=CTL["c"], refused=refused))
        if p == "/console":
            since = int(parse_qs(q).get("since", ["0"])[0]); return self._j([r for r in CONSOLE if r[0] > since])
        if p == "/cmds": return self._j([unquote(x) for x in CMDS])
        if p == "/reset": CMDS.clear(); return self._j({})
        if p == "/dead": DEAD["on"] = q == "1"; return self._j({})
        if p == "/ctl": CTL["c"] = q; return self._j({})
        if p == "/patch":
            with LOCK:
                patch(json.loads(unquote(q)))
            return self._j({})
        if p == "/report": REP.append(json.loads(unquote(q))); return self._j({})
        self.send_error(404)


srv = ThreadingHTTPServer(("127.0.0.1", 8199), H); srv.daemon_threads = True
threading.Thread(target=srv.serve_forever, daemon=True).start()
prof = tempfile.mkdtemp(prefix=".ui-browser-", dir=HERE)
ff = launch(prof, "http://127.0.0.1:8199/h")
t0 = time.time()
while time.time() - t0 < 150 and not any(r.get("done") or r.get("step") == "error" for r in REP):
    time.sleep(0.3)
ff.terminate(); ff.wait(timeout=10); shutil.rmtree(prof, ignore_errors=True)
R = {r["step"]: r for r in REP}


def got(step):
    return R.get(step, {})


check("page ran every step without a script error", "dead" in R and "error" not in R and "jserror" not in R,
      str(R.get("error") or R.get("jserror") or "stopped before the end"))
check("opening the page asks nothing: no popup, nothing inert",
      got("startup").get("open") == 0 and got("startup").get("inert") is False, str(got("startup")))
b = got("boot")
check("none of the removed parts is in the page (WASP, SEEK, ASTERIX, ENGAGE, LOCK, pad, dial, tape, mode dialog)",
      b.get("gone") == [], str(b.get("gone")))
check("Seeker only: its own light blue, the title and the brand say SEEKER",
      b.get("mode") == "normal" and b.get("bodyBg") == "rgb(226, 237, 247)" and b.get("title") == "SEEKER"
      and b.get("brand", "").startswith("SEEKER"), str({k: b.get(k) for k in ("mode", "bodyBg", "title", "brand")}))
check("three status tiles: FC mode, GPS / Compass, Detector", b.get("tiles") == ["c_mode", "c_sgps", "c_ai"], str(b.get("tiles")))
check("tiles filled from the state", b.get("fc") == "ALT_HOLD" and "ok" in b.get("fccls", "") and b.get("gps") == "14 sat / YES"
      and b.get("ai") == "28 fps" and b.get("aik", "").startswith("TensorRT 640"), str(b))
check("top right: the drone battery and the Jetson power", b.get("batt") == "92%" and b.get("jet") == "5.05V", str(b))
check("three tools: Detection, MISSIONS, Geofence", b.get("tools") == ["Detection", "MISSIONS", "Geofence"], str(b.get("tools")))
check("one big button: ABORT, off while no mission runs", b.get("acts") == ["s_abort"] and b.get("abortDis") is True
      and b.get("abortSub") == "no mission running", str(b))
check("the detection box on the video; no line on it in PILOT", b.get("tgt") is True and b.get("badge") is False, str(b))
check("no mission HUD on the ground", b.get("hud") is False)
check("a ☰ menu top-left", b.get("menuTL") is True)
check("the buttons fit the phone (ABORT inside the 390 px width)", b.get("abR", 999) <= 390, str(b.get("abR")))
check("the picture stays 4:3", abs(b.get("vbW", 0) / max(1, b.get("vbH", 1)) - 4 / 3) < 0.02, f"{b.get('vbW')} x {b.get('vbH')}")
check("no geofence yet: the Geofence chip says NONE", b.get("fence") == "NONE", str(b.get("fence")))
dt = got("det")
check("Detection opens its popup and shows the state", dt.get("open") and dt.get("skyOn") and dt.get("engOn")
      and "1640×1232" in dt.get("camNow", ""), str(dt))
check("Detection: an unsaved follower default shows its save button, the camera's does not",
      dt.get("unsaved") is True and dt.get("camUnsaved") is False, str(dt))
check("Detection: sky gate, follower, camera, engine, stabilization and save-as-default send their commands",
      sorted(got("det_cmds").get("cmds", [])[:5]) == ["cam=60", "engine=960", "follow=off", "sky=off", "stabilization=on"]
      and got("det_cmds").get("cmds", [])[5:] == ["def=det:follow"],
      str(got("det_cmds")))
mn = got("menu")
check("☰ menu: the logo, DETECTION, the fixed 90° camera; no flight-mode cards, no MESSAGES",
      mn.get("open") and mn.get("logo") and mn.get("entries") == ["DETECTION"] and mn.get("cards") == 0
      and mn.get("messages") is False and mn.get("cam") == "Camera angle 90° · fixed", str(mn))
check("menu DETECTION closes the menu and opens Detection", got("menu_det") == {"step": "menu_det", "menu": False, "det": True},
      str(got("menu_det")))
fd = got("fence_draft")
check("Geofence: a circle around the drone is ready to save", fd.get("dis") is False and fd.get("txt") == "Save geofence", str(fd))
fc = got("fence_cmds")
check("Geofence: Save sends fence=set with the points; the chip turns ON",
      len(fc.get("cmds", [])) == 1 and fc["cmds"][0].startswith("fence=set:[[") and fc.get("chip") == "ON", str(fc))
check("ABORT with no mission: off, says so", got("idle_abort").get("dis") is True
      and got("idle_abort").get("sub") == "no mission running", str(got("idle_abort")))
ls = got("list")
check("MISSIONS: every mission of the catalog and the three limits",
      ls.get("open") and ls.get("ids") == [m["id"] for m in SM.CATALOG] and ls.get("limits") == len(SM.LIMITS), str(ls))
ms = got("mission")
check(f"{FLY}: ready, START {FLY} enabled", ms.get("open") and ms.get("dis") is False and ms.get("start") == "START " + FLY
      and ms.get("ready", "").startswith("READY"), str(ms))
rh = got("running_here")
check("started from its screen: the mission runs there with ABORT · RTL instead of START",
      rh.get("open") and rh.get("startHidden") and rh.get("live") and rh.get("now") == make_run(FLY)["steps"][1], str(rh))
hd = got("hud")
check("main screen in a mission: the HUD instead of the tools, ABORT on with the abort action",
      hd.get("hud") and hd.get("tools") is False and hd.get("abortVis") and hd.get("abortDis") is False
      and hd.get("abortSub") == "ABORT action: RTL" and hd.get("run"), str(hd))
check("in a mission: GUIDED is fine on the FC tile, the step on the video",
      hd.get("fc") == "GUIDED" and "ok" in hd.get("fccls", "") and hd.get("badge", "").startswith(FLY + " · ")
      and hd.get("name", "").startswith(FLY + " · "), str(hd))
check("in a mission: no throttle warning and no NEXT until asked", hd.get("warn") is False and hd.get("next") is False, str(hd))
check("in a mission: the geofence cannot be saved", got("fence_locked").get("dis") is True, str(got("fence_locked")))
h2 = got("hud2")
check("HUD: NEXT, RTL, LAND and the throttle warning when the mission asks",
      h2.get("next") and h2.get("rtl") and h2.get("land") and h2.get("warn") and h2.get("state") == "WAITING", str(h2))
check("HUD: NEXT, RTL and LAND send msn=next, msn=after:RTL, msn=after:LAND",
      sorted(got("hud_cmds").get("cmds", [])) == ["msn=after:LAND", "msn=after:RTL", "msn=next"], str(got("hud_cmds")))
al = got("alert")
check("an alert shows on the video", al.get("vis") and al.get("txt", "").startswith("GEOFENCE"), str(al))
check("the alert is reported shown, then OK'd", got("alert_cmds").get("cmds") == ["msn=alertshown:3", "msn=alertok:3"],
      str(got("alert_cmds")))
rs = got("result")
check("ABORT sends abort=1 and the result opens", rs.get("open") and rs.get("verdict") == "INCOMPLETE"
      and rs.get("cmds") == ["abort=1"], str(rs))
af = got("after")
check("DONE dismisses the result: back to the tools, ABORT off again",
      af.get("result") is False and af.get("hud") is False and af.get("tools") and af.get("abortDis") is True
      and af.get("abortSub") == "no mission running" and af.get("cmds") == ["msn=dismiss"], str(af))
le = got("lease")
check("another phone has control: tools and settings locked", le.get("tools") and le.get("sky") and le.get("abortDis"), str(le))
check("another phone has control: a refused command says so", got("lease409").get("on")
      and got("lease409").get("toast") == "another phone has control", str(got("lease409")))
check("link dead: the red cover shows", got("dead").get("cover") is True)
bad = []
for q in ALL_CMDS:
    for k, v in parse_qs(q, keep_blank_values=True).items():
        if k not in ALLOWED or (k == "def" and not v[0].startswith("det:")) \
                or (k == "msn" and re.match(r"(cue|offer):|start:SEEK", v[0])):
            bad.append(q)
check("every command the page sent is one the app accepts", not bad and len(ALL_CMDS) > 10, str(bad or len(ALL_CMDS)))

DEAD["on"] = False
ST.clear(); ST.update(fresh_state())
SIZES = [("small phone", 320, 568), ("phone 360", 360, 640), ("phone 390", 390, 844), ("tablet upright", 820, 1180), ("tablet upright small", 768, 1024), ("tablet sideways", 1180, 820),
         ("tablet sideways small", 1024, 768), ("laptop", 1366, 657), ("desktop", 1920, 1080)]
LAYOUT = ("""<!doctype html><html><body style="margin:0">%s<script>
function rep(o){fetch('/report?'+encodeURIComponent(JSON.stringify(o)));}
function box(e){var r=e.getBoundingClientRect();return {l:r.left,t:r.top,r:r.right,b:r.bottom,w:r.width,h:r.height};}
[].forEach.call(document.querySelectorAll('iframe'), function(f){ f.onload=function(){ var d=f.contentDocument, W=f.contentWindow,
 q=function(s){return d.querySelector(s)};
 (function ready(){ if(!d.body.getAttribute('data-phase')) return setTimeout(ready,50);
  setTimeout(function(){ var all=[].filter.call(d.querySelectorAll('.app button, .tile, #vbox'),function(e){return e.getClientRects().length>0}).map(box);
   rep({step:'layout_'+f.id, vw:W.innerWidth, vh:W.innerHeight, vb:box(q('#vbox')), tiles:box(q('.tiles')),
     tileTops:[].filter.call(d.querySelectorAll('.tile'),function(t){return t.getClientRects().length>0}).map(function(t){return box(t).t}),
     ui:box(q('#seeker_ui')), tools:[].filter.call(d.querySelectorAll('#seeker_tools .sktool'),function(t){return t.getClientRects().length>0}).map(box),
     acts:[].filter.call(d.querySelectorAll('#seeker_actions .big'),function(t){return t.getClientRects().length>0}).map(box),
     top:box(q('.brand')), logo:box(q('.logo')), logoOk:q('.logo').complete && q('.logo').naturalWidth+q('.logo').naturalHeight>0,
     out:all.filter(function(r){return r.w>0&&(r.l<-1||r.t<-1||r.r>W.innerWidth+1||r.b>W.innerHeight+1);}).length,
     sw:d.documentElement.scrollWidth});
  }, 400); })(); }; });
</script></body></html>""" % "".join(f'<iframe id=f{i} src="/" width={w} height={h} style="border:0;display:block"></iframe>'
                                     for i, (_, w, h) in enumerate(SIZES))).encode()
HARNESS = LAYOUT
REP.clear()
prof = tempfile.mkdtemp(prefix=".ui-browser-", dir=HERE)
ff = launch(prof, "http://127.0.0.1:8199/h", 1920, 1080)
t0 = time.time()
while time.time() - t0 < 90 and len({r.get("step") for r in REP if r.get("step", "").startswith("layout_")}) < len(SIZES):
    time.sleep(0.3)
ff.terminate(); ff.wait(timeout=10); shutil.rmtree(prof, ignore_errors=True)
R = {r["step"]: r for r in REP}

for i, (name, w, h) in enumerate(SIZES):
    L = R.get(f"layout_f{i}")
    if not L:
        check(f"{name} {w}x{h}: page ran", False); continue
    vb, tl = L["vb"], L["tiles"]
    check(f"{name} {w}x{h}: every control, tile and the picture inside the screen, no sideways scroll",
          L["out"] == 0 and L["sw"] <= w, f"out {L['out']} scrollW {L['sw']}")
    check(f"{name}: the picture stays 4:3", abs(vb["w"] / vb["h"] - 4 / 3) < 0.02, f"{vb['w']:.0f}x{vb['h']:.0f}")
    check(f"{name}: three status tiles in one row", len(L["tileTops"]) == 3 and max(L["tileTops"]) - min(L["tileTops"]) < 1,
          str(L["tileTops"]))
    check(f"{name}: the IKnowHow Defence logo loads", L["logoOk"])
    side = w >= 700 or (w >= 560 and w > h)
    ui = L["ui"]
    check(f"{name}: the Seeker panel {'beside' if side else 'under'} the picture",
          ui["l"] >= vb["r"] - 1 if side else ui["t"] >= vb["b"] - 1, f"panel {ui}, picture {vb}")
    tools, acts = L["tools"], L["acts"]
    check(f"{name}: three tools and ABORT, all big enough to tap",
          len(tools) == 3 and len(acts) == 1 and all(t["h"] >= 44 for t in tools + acts),
          " ".join(f"{t['w']:.0f}x{t['h']:.0f}" for t in tools + acts))
    check(f"{name}: ABORT as wide as the tools above it, no empty slot beside it",
          len(acts) == 1 and len(tools) == 3 and abs(acts[0]["l"] - min(t["l"] for t in tools)) < 1
          and abs(acts[0]["r"] - max(t["r"] for t in tools)) < 1, f"abort {acts}, tools {tools}")

print(f"{len(PASSED)} passed, {len(FAILED)} failed")
if FAILED:
    sys.exit(1)
