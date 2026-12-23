#!/usr/bin/env python3
"""드론 시뮬레이터 버튼 실습 프로그램 (Ubuntu 22.04, ArduPilot SITL)

실행:  python3 drone_sim_gui.py
필요:  sudo apt install -y python3-tk
       ~/ardupilot 설치 완료 (install-prereqs-ubuntu.sh)

버튼을 누르면 실제 명령어가 화면에 표시되고 그대로 실행됩니다.
"""
import fcntl
import os
import pty
import queue
import re
import shutil
import signal
import subprocess
import termios
import threading
import time
import tkinter as tk
from tkinter import font as tkfont
from tkinter import messagebox, scrolledtext

# ---------------- 수업에 맞게 바꿀 수 있는 값 ----------------
ARDUPILOT = os.path.expanduser("~/ardupilot")
# 이름: 위도,경도,해발고도(m),기수방향(도).  None = 좌표 없이 실행
PLACES = [
    ("기본 위치 (좌표 없음)", None),
    ("한국교통대 충주캠퍼스 운동장", "36.967887,127.868959,100,0"),
]
TAKEOFF_ALT = 20        # 이륙 높이(m)
STATUS_PORT = 14570     # 이 프로그램이 드론 상태를 받는 포트
# -------------------------------------------------------------

AUTOTEST = os.path.join(ARDUPILOT, "Tools", "autotest")
SIM = os.path.join(AUTOTEST, "sim_vehicle.py")
ANSI = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]|\x1b\][^\x07]*\x07|\x1b[=>()][A-Z0-9]?")
PREARM_OK = 0x10000000  # MAV_SYS_STATUS_PREARM_CHECK

BG, CARD, INK, MUTED = "#f3f5f7", "#ffffff", "#1c2733", "#5b6875"
NEXT, IDLE, STOP = "#1266c4", "#e1e6eb", "#c62828"


def make_env():
    env = dict(os.environ)
    dirs = [AUTOTEST]
    for venv in (os.path.expanduser("~/venv-ardupilot/bin"),
                 os.path.join(ARDUPILOT, "venv-ardupilot", "bin")):
        if os.path.isdir(venv):
            dirs.append(venv)
    dirs.append(os.path.expanduser("~/.local/bin"))
    env["PATH"] = ":".join(dirs + [env.get("PATH", "")])
    return env


class App:
    def __init__(self, root):
        self.root = root
        self.q = queue.Queue()
        self.proc = None
        self.fd = None
        self.checked = False
        self.stopping = False
        self.flew = False
        self.started_at = 0
        self.reset_state()
        self.build()
        self.start_listener()
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.tick()

    def reset_state(self):
        self.st = dict(last=0, mode="-", armed=False, alt=0.0,
                       ready=False, ekf=False, lat=None, lon=None)

    # ---------------- 화면 ----------------
    def build(self):
        r = self.root
        r.title("드론 시뮬레이터 버튼 실습")
        r.configure(bg=BG)
        r.geometry("1100x760")
        r.minsize(960, 700)
        fams = set(tkfont.families())
        fam = next((f for f in ("Noto Sans CJK KR", "NanumGothic", "UnDotum")
                    if f in fams), "TkDefaultFont")
        self.f = lambda size, w="normal": (fam, size, w)

        self.guide = tk.Label(r, bg=INK, fg="white", font=self.f(15, "bold"),
                              anchor="w", padx=18, pady=14, justify="left")
        self.guide.pack(fill="x")

        body = tk.Frame(r, bg=BG)
        body.pack(fill="both", expand=True, padx=14, pady=12)
        left = tk.Frame(body, bg=BG, width=400)
        left.pack(side="left", fill="y")
        left.pack_propagate(False)
        right = tk.Frame(body, bg=BG)
        right.pack(side="left", fill="both", expand=True, padx=(14, 0))

        c = self.card(left, "1. 준비")
        self.b_check = self.button(c, "설치 확인", self.check)

        c = self.card(left, "2. 시뮬레이터 켜기")
        self.place = tk.IntVar(value=0)
        self.radios = []
        for i, (name, _) in enumerate(PLACES):
            b = tk.Radiobutton(c, text=name, variable=self.place, value=i,
                               bg=CARD, fg=INK, font=self.f(11), anchor="w",
                               highlightthickness=0, activebackground=CARD)
            b.pack(fill="x")
            self.radios.append(b)
        first = not os.path.exists(os.path.join(ARDUPILOT, "eeprom.bin"))
        self.wipe = tk.BooleanVar(value=first)
        self.c_wipe = tk.Checkbutton(
            c, text="설정 초기화 (-w, 처음 한 번만)", variable=self.wipe,
            bg=CARD, fg=INK, font=self.f(11), anchor="w",
            highlightthickness=0, activebackground=CARD)
        self.c_wipe.pack(fill="x")
        self.b_start = self.button(c, "시뮬레이터 시작", self.start)

        c = self.card(left, "3. 비행하기")
        self.b_guided = self.button(c, "① GUIDED 모드로 바꾸기",
                                    lambda: self.send("mode guided"))
        self.b_arm = self.button(c, "② 시동 걸기",
                                 lambda: self.send("arm throttle"))
        self.b_take = self.button(c, f"③ {TAKEOFF_ALT}m 이륙",
                                  lambda: self.send(f"takeoff {TAKEOFF_ALT}"))
        row = tk.Frame(c, bg=CARD)
        row.pack(fill="x")
        self.b_land = self.button(row, "④ 착륙",
                                  lambda: self.send("mode land"), side="left")
        self.b_rtl = self.button(row, "출발점 복귀",
                                 lambda: self.send("rtl"), side="left")

        c = self.card(left, "4. 끝내기")
        self.b_stop = self.button(c, "멈추기  (Ctrl+C 와 같음)", self.stop)

        s = tk.Frame(right, bg=CARD, padx=14, pady=10)
        s.pack(fill="x")
        self.vals = {}
        for i, k in enumerate(("상태", "모드", "시동", "높이")):
            f = tk.Frame(s, bg=CARD)
            f.grid(row=0, column=i, sticky="w")
            s.columnconfigure(i, weight=1, uniform="v")
            tk.Label(f, text=k, bg=CARD, fg=MUTED, font=self.f(10)).pack(anchor="w")
            v = tk.Label(f, text="-", bg=CARD, fg=INK, font=self.f(14, "bold"))
            v.pack(anchor="w")
            self.vals[k] = v
        self.pos = tk.Label(s, text="위치: -", bg=CARD, fg=MUTED, font=self.f(10))
        self.pos.grid(row=1, column=0, columnspan=4, sticky="w", pady=(6, 0))

        tk.Label(right, text="방금 실행한 명령어 (터미널에서는 이렇게 입력합니다)",
                 bg=BG, fg=MUTED, font=self.f(10)).pack(anchor="w", pady=(12, 2))
        self.cmd = tk.Label(right, text="아직 없음", bg="#fff6d6", fg=INK,
                            font=("DejaVu Sans Mono", 11), anchor="w",
                            justify="left", padx=12, pady=10, wraplength=620)
        self.cmd.pack(fill="x")
        tk.Label(right, text="프로그램이 출력하는 내용", bg=BG, fg=MUTED,
                 font=self.f(10)).pack(anchor="w", pady=(12, 2))
        self.log = scrolledtext.ScrolledText(
            right, bg="#10161d", fg="#d7e0e8", font=("DejaVu Sans Mono", 9),
            state="disabled", wrap="char", relief="flat", height=10)
        self.log.pack(fill="both", expand=True)

    def card(self, parent, title):
        f = tk.Frame(parent, bg=CARD, padx=14, pady=8)
        f.pack(fill="x", pady=(0, 10))
        tk.Label(f, text=title, bg=CARD, fg=INK,
                 font=self.f(12, "bold")).pack(anchor="w", pady=(0, 4))
        return f

    def button(self, parent, text, fn, side="top"):
        b = tk.Button(parent, text=text, command=fn, font=self.f(12, "bold"),
                      relief="flat", bd=0, pady=7, highlightthickness=0)
        b.pack(side=side, fill="x", expand=(side == "left"), pady=3,
               padx=(0, 4) if side == "left" else 0)
        return b

    @staticmethod
    def paint(b, on, color=IDLE):
        fg = "white" if color in (NEXT, STOP) else INK
        b.configure(state="normal" if on else "disabled",
                    bg=color if on else IDLE, fg=fg, activebackground=color,
                    activeforeground=fg, disabledforeground="#98a3ad")

    def write(self, text):
        self.log.configure(state="normal")
        self.log.insert("end", text)
        if int(self.log.index("end-1c").split(".")[0]) > 3000:
            self.log.delete("1.0", "1000.0")
        self.log.see("end")
        self.log.configure(state="disabled")

    # ---------------- 동작 ----------------
    def check(self):
        env = make_env()
        bad = []
        if not os.path.exists(SIM):
            bad.append(f"sim_vehicle.py가 없습니다.\n  찾은 위치: {SIM}\n"
                       "  → ArduPilot을 홈 폴더에 다시 받으세요.")
        if not shutil.which("mavproxy.py", path=env["PATH"]):
            bad.append("mavproxy.py가 없습니다.\n"
                       "  → install-prereqs-ubuntu.sh -y 를 다시 실행하세요.")
        try:
            import pymavlink  # noqa: F401
        except ImportError:
            bad.append("pymavlink가 없습니다.\n"
                       "  → python3 -m pip install --user pymavlink")
        if bad:
            self.write("\n[설치 확인] 문제가 있습니다.\n" + "\n".join(bad) + "\n")
            messagebox.showerror("선생님을 불러 주세요", "\n\n".join(bad))
            return
        self.checked = True
        self.write("\n[설치 확인] 모두 정상입니다.\n")

    def start(self):
        if self.proc:
            return
        args = ["-v", "copter", "--console", "--map"]
        loc = PLACES[self.place.get()][1]
        if loc:
            args += ["-l", loc]
        if self.wipe.get():
            args.append("-w")
        self.cmd.configure(text="cd ~/ardupilot\nsim_vehicle.py " + " ".join(args))
        # 드론 상태를 이 창에도 보내기 위한 출력 추가
        args += ["--out", f"127.0.0.1:{STATUS_PORT}"]
        self.write("\n$ sim_vehicle.py " + " ".join(args) + "\n")

        master, slave = pty.openpty()

        def child():
            os.setsid()
            fcntl.ioctl(slave, termios.TIOCSCTTY, 0)

        try:
            self.proc = subprocess.Popen(
                [SIM] + args, cwd=ARDUPILOT, env=make_env(), stdin=slave,
                stdout=slave, stderr=slave, preexec_fn=child, close_fds=True)
        except OSError as e:
            os.close(master)
            messagebox.showerror("시작하지 못했습니다", str(e))
            return
        finally:
            os.close(slave)
        self.fd = master
        self.reset_state()
        self.flew = False
        self.stopping = False
        self.started_at = time.time()
        self.wipe.set(False)
        threading.Thread(target=self.reader, args=(self.proc, master),
                         daemon=True).start()

    def reader(self, proc, fd):
        while True:
            try:
                data = os.read(fd, 4096)
            except OSError:
                break
            if not data:
                break
            text = ANSI.sub("", data.decode("utf-8", "replace"))
            self.q.put(("log", text.replace("\r\n", "\n").replace("\r", "\n")))
        self.q.put(("end", proc.wait()))

    def send(self, text):
        if self.fd is None:
            return
        self.cmd.configure(text=text)
        os.write(self.fd, (text + "\n").encode())

    def stop(self):
        if not self.proc or self.stopping:
            return
        self.stopping = True
        self.cmd.configure(text="Ctrl+C   (Ctrl을 누른 채 C)")
        os.write(self.fd, b"\x03")   # 터미널에서 Ctrl+C를 누른 것과 같음
        proc = self.proc
        self.root.after(8000, lambda: self.force(proc, signal.SIGTERM))
        self.root.after(12000, lambda: self.force(proc, signal.SIGKILL))

    @staticmethod
    def force(proc, sig):
        if proc.poll() is None:
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                pass

    # ---------------- 드론 상태 받기 ----------------
    def start_listener(self):
        try:
            from pymavlink import mavutil
        except ImportError:
            return

        def run():
            try:
                m = mavutil.mavlink_connection(f"udpin:127.0.0.1:{STATUS_PORT}")
            except OSError:
                self.q.put(("log", f"\n[오류] 포트 {STATUS_PORT}가 사용 중입니다. "
                                   "이 프로그램이 이미 켜져 있는지 확인하세요.\n"))
                return
            while True:
                msg = m.recv_match(blocking=True, timeout=1)
                if msg is None or msg.get_srcComponent() != 1:
                    continue
                t = msg.get_type()
                if t == "HEARTBEAT":
                    self.q.put(("st", dict(
                        last=time.time(), mode=mavutil.mode_string_v10(msg),
                        armed=bool(msg.base_mode & 128))))
                elif t == "SYS_STATUS":
                    self.q.put(("st", dict(ready=bool(
                        msg.onboard_control_sensors_health & PREARM_OK))))
                elif t == "EKF_STATUS_REPORT":
                    # 16 = 절대 수평 위치를 추정할 수 있음(GPS 사용 중)
                    self.q.put(("st", dict(ekf=bool(msg.flags & 16))))
                elif t == "GLOBAL_POSITION_INT":
                    self.q.put(("st", dict(alt=msg.relative_alt / 1000,
                                           lat=msg.lat / 1e7, lon=msg.lon / 1e7)))
        threading.Thread(target=run, daemon=True).start()

    # ---------------- 안내와 버튼 색 ----------------
    def tick(self):
        for _ in range(500):
            try:
                kind, v = self.q.get_nowait()
            except queue.Empty:
                break
            if kind == "log":
                self.write(v)
            elif kind == "st" and self.proc:
                self.st.update(v)
            elif kind == "end":
                os.close(self.fd)
                asked = self.stopping
                self.proc = self.fd = None
                self.stopping = False
                self.reset_state()
                self.write("\n[멈춤] 시뮬레이터가 끝났습니다.\n")
                if not asked:
                    self.write("[안내] 저절로 끝났다면 위쪽 내용에서 오류를 확인하세요.\n")
        self.refresh()
        self.root.after(200, self.tick)

    def refresh(self):
        s = self.st
        on = self.proc is not None and not self.stopping
        link = on and time.time() - s["last"] < 5
        ready = link and s["ready"] and s["ekf"]
        air = link and s["armed"] and s["alt"] > 1.0
        guided = link and s["mode"] == "GUIDED"
        if air:
            self.flew = True

        if self.stopping:
            text, nxt = "멈추는 중입니다. 잠시 기다리세요.", None
        elif not self.checked:
            text, nxt = "파란색 [설치 확인] 버튼을 누르세요.", self.b_check
        elif not on:
            text, nxt = ("위치를 고르고 파란색 [시뮬레이터 시작] 버튼을 누르세요.",
                         self.b_start)
        elif not link:
            text, nxt = ("시뮬레이터를 켜는 중입니다. 기다리세요. "
                         "처음에는 10분 넘게 걸릴 수 있습니다."
                         f"  ({int(time.time() - self.started_at)}초)", None)
        elif air and s["mode"] in ("LAND", "RTL"):
            text, nxt = "내려오는 중입니다. 높이가 0이 될 때까지 기다리세요.", None
        elif air and s["alt"] < TAKEOFF_ALT - 1:
            text, nxt = "올라가는 중입니다. 높이 숫자를 보세요.", None
        elif air:
            text, nxt = "떠 있습니다. [④ 착륙]을 누르세요.", self.b_land
        elif self.flew and s["armed"]:
            text, nxt = "땅에 닿았습니다. 시동이 꺼질 때까지 기다리세요.", None
        elif self.flew:
            text, nxt = "비행 성공! [멈추기]를 누르면 끝납니다.", self.b_stop
        elif not ready and not s["armed"]:
            text, nxt = "드론이 GPS를 찾는 중입니다. 상태가 '비행 가능'이 될 때까지 기다리세요.", None
        elif not guided:
            text, nxt = "[① GUIDED 모드로 바꾸기]를 누르세요.", self.b_guided
        elif not s["armed"]:
            text, nxt = "[② 시동 걸기]를 누르세요. 그다음 10초 안에 이륙해야 합니다.", self.b_arm
        else:
            text, nxt = f"지금 바로 [③ {TAKEOFF_ALT}m 이륙]을 누르세요!", self.b_take
        self.guide.configure(text=text)

        enabled = {
            self.b_check: not on and not self.stopping,
            self.b_start: self.checked and self.proc is None,
            self.b_guided: ready or (link and s["armed"]),
            self.b_arm: ready and guided and not s["armed"],
            self.b_take: guided and s["armed"] and not air,
            self.b_land: air, self.b_rtl: air,
        }
        for b, e in enabled.items():
            self.paint(b, bool(e), NEXT if b is nxt else IDLE)
        self.paint(self.b_stop, on, STOP)
        for w in self.radios + [self.c_wipe]:
            w.configure(state="normal" if self.proc is None else "disabled")

        self.vals["상태"].configure(
            text="꺼짐" if not on else "켜는 중" if not link
            else "비행 중" if air else "비행 가능" if ready or s["armed"] else "GPS 찾는 중")
        self.vals["모드"].configure(text=s["mode"] if link else "-")
        self.vals["시동"].configure(text=("켜짐" if s["armed"] else "꺼짐") if link else "-")
        self.vals["높이"].configure(text=f"{max(s['alt'], 0):.1f} m" if link else "-")
        self.pos.configure(text=f"위치: 위도 {s['lat']:.6f}, 경도 {s['lon']:.6f}"
                           if link and s["lat"] else "위치: -")

    def on_close(self):
        if self.proc:
            if not messagebox.askokcancel("끝내기", "시뮬레이터를 멈추고 창을 닫을까요?"):
                return
            proc = self.proc
            if proc:
                self.stop()
                try:
                    proc.wait(10)
                except subprocess.TimeoutExpired:
                    self.force(proc, signal.SIGKILL)
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = App(root)
    root.mainloop()
