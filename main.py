import sys
import serial
import serial.tools.list_ports
from PyQt6.QtCore import QTimer
from PyQt6.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout, QLabel, QPushButton,
    QComboBox, QLineEdit, QTextEdit, QGridLayout, QTabWidget, QListWidget,
    QListWidgetItem
)

JOINT_NAMES = ["J1 Base", "J2 Spalla", "J3 Gomito"]

class RobotGUI(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("HELP3D Robot Controller v0.6.3 (UNO 3-Axis)")

        self.ser = None
        self.timer = QTimer()
        self.timer.timeout.connect(self.read_serial)

        self.pending_sync = False
        self.last_state = "IDLE"
        self.last_jpos = [0.0, 0.0, 0.0]

        self.pending_teach_capture = False  # waiting for STATUS then M114

        self.teach_points = []

        self.build_ui()

    # ---------------- UI ----------------
    def build_ui(self):
        root = QVBoxLayout()

        top = QHBoxLayout()
        self.port = QComboBox()
        self.refresh_ports()
        self.btn_refresh = QPushButton("Refresh")
        self.btn_refresh.clicked.connect(self.refresh_ports)
        self.btn_conn = QPushButton("Connect")
        self.btn_conn.clicked.connect(self.toggle_conn)
        top.addWidget(QLabel("Port:"))
        top.addWidget(self.port)
        top.addWidget(self.btn_refresh)
        top.addWidget(self.btn_conn)
        root.addLayout(top)

        self.tabs = QTabWidget()
        root.addWidget(self.tabs)

        self.tabs.addTab(self.tab_control(), "Control")
        self.tabs.addTab(self.tab_config(), "Config")
        self.tabs.addTab(self.tab_teach(), "Teach")

        self.log = QTextEdit()
        self.log.setReadOnly(True)
        root.addWidget(QLabel("Serial Log:"))
        root.addWidget(self.log)

        self.setLayout(root)
        self.resize(980, 720)

    def tab_control(self):
        w = QWidget()
        lay = QVBoxLayout(w)

        # HOME
        row = QHBoxLayout()
        b_home = QPushButton("GO HOME")
        b_home.clicked.connect(lambda: self.send("HOME"))
        b_hset = QPushButton("SET CURRENT AS HOME")
        b_hset.clicked.connect(lambda: self.send("HOMESET"))
        row.addWidget(b_home); row.addWidget(b_hset); row.addStretch()
        lay.addLayout(row)

        # JOG
        lay.addWidget(QLabel("Jog:"))
        jog_top = QHBoxLayout()
        jog_top.addWidget(QLabel("Step (deg):"))
        self.jog_step = QComboBox()
        self.jog_step.addItems(["0.1","0.5","1.0","5.0","10.0"])
        self.jog_step.setCurrentText("1.0")
        jog_top.addWidget(self.jog_step)
        jog_top.addWidget(QLabel("Feed (deg/s):"))
        self.jog_feed = QLineEdit("10")
        self.jog_feed.setFixedWidth(70)
        jog_top.addWidget(self.jog_feed)
        jog_top.addStretch()
        lay.addLayout(jog_top)

        grid = QGridLayout()
        for i, name in enumerate(JOINT_NAMES):
            grid.addWidget(QLabel(name), i, 0)
            bminus = QPushButton("−"); bplus = QPushButton("+")
            bminus.setFixedWidth(40); bplus.setFixedWidth(40)
            bminus.clicked.connect(lambda _, ax=i: self.jog(ax, -1))
            bplus.clicked.connect(lambda _, ax=i: self.jog(ax, +1))
            grid.addWidget(bminus, i, 1)
            grid.addWidget(bplus, i, 2)
        lay.addLayout(grid)

        # JMOVE
        lay.addWidget(QLabel("JMOVE (deg):"))
        grid2 = QGridLayout()
        self.jmove_ed = []
        for i, name in enumerate(JOINT_NAMES):
            grid2.addWidget(QLabel(name), i, 0)
            e = QLineEdit("0"); e.setFixedWidth(70)
            self.jmove_ed.append(e)
            grid2.addWidget(e, i, 1)
        grid2.addWidget(QLabel("Feed F (deg/s):"), 0, 2)
        self.jmove_feed = QLineEdit("20"); self.jmove_feed.setFixedWidth(70)
        grid2.addWidget(self.jmove_feed, 0, 3)
        lay.addLayout(grid2)

        b = QPushButton("Send JMOVE")
        b.clicked.connect(self.send_jmove)
        lay.addWidget(b)

        # Gripper + EStop
        row2 = QHBoxLayout()
        bo = QPushButton("Gripper Open"); bc = QPushButton("Gripper Close")
        bo.clicked.connect(lambda: self.send("GRIP OPEN"))
        bc.clicked.connect(lambda: self.send("GRIP CLOSE"))
        row2.addWidget(bo); row2.addWidget(bc); row2.addStretch()
        lay.addLayout(row2)

        est = QPushButton("EMERGENCY STOP (M112)")
        est.clicked.connect(lambda: self.send("M112"))
        lay.addWidget(est)

        return w

    def tab_config(self):
        w = QWidget()
        lay = QVBoxLayout(w)

        # Blend
        row = QHBoxLayout()
        row.addWidget(QLabel("Blend (0..0.8):"))
        self.blend = QLineEdit("0.50"); self.blend.setFixedWidth(70)
        row.addWidget(self.blend)
        b = QPushButton("Set BLEND")
        b.clicked.connect(self.send_blend)
        row.addWidget(b)
        row.addStretch()
        lay.addLayout(row)

        # Motion
        row = QHBoxLayout()
        row.addWidget(QLabel("Max speed (deg/s):"))
        self.maxspeed = QLineEdit("20"); self.maxspeed.setFixedWidth(70)
        row.addWidget(self.maxspeed)
        row.addWidget(QLabel("Max accel (deg/s²):"))
        self.maxaccel = QLineEdit("80"); self.maxaccel.setFixedWidth(70)
        row.addWidget(self.maxaccel)
        b = QPushButton("Send MOTION")
        b.clicked.connect(self.send_motion)
        row.addWidget(b)
        row.addStretch()
        lay.addLayout(row)

        # Profile
        row = QHBoxLayout()
        row.addWidget(QLabel("Profile:"))
        self.profile = QComboBox()
        self.profile.addItems(["0 - TRAP","1 - SOFT","2 - SILK"])
        row.addWidget(self.profile)
        row.addWidget(QLabel("SmoothK:"))
        self.smoothk = QLineEdit("1.2"); self.smoothk.setFixedWidth(70)
        row.addWidget(self.smoothk)
        b = QPushButton("Send Profile")
        b.clicked.connect(self.send_profile)
        row.addWidget(b)
        row.addStretch()
        lay.addLayout(row)

        # Limits
        lay.addWidget(QLabel("Joint limits (deg):"))
        g = QGridLayout()
        g.addWidget(QLabel("Axis"),0,0); g.addWidget(QLabel("Min"),0,1); g.addWidget(QLabel("Max"),0,2)
        self.lim_min=[]; self.lim_max=[]
        for i,n in enumerate(JOINT_NAMES):
            g.addWidget(QLabel(n), i+1, 0)
            emin = QLineEdit("-20"); emax = QLineEdit("20")
            emin.setFixedWidth(80); emax.setFixedWidth(80)
            self.lim_min.append(emin); self.lim_max.append(emax)
            g.addWidget(emin, i+1, 1); g.addWidget(emax, i+1, 2)
        lay.addLayout(g)
        b = QPushButton("Send Limits (JLIM)")
        b.clicked.connect(self.send_limits)
        lay.addWidget(b)

        # Steps/DirInv
        lay.addWidget(QLabel("Steps/deg & DIR invert:"))
        g2 = QGridLayout()
        g2.addWidget(QLabel("Axis"),0,0); g2.addWidget(QLabel("Steps/deg"),0,1); g2.addWidget(QLabel("DIRINV (0/1)"),0,2)
        self.steps=[]; self.dirinv=[]
        for i,n in enumerate(JOINT_NAMES):
            g2.addWidget(QLabel(n), i+1, 0)
            es = QLineEdit("85.3333"); es.setFixedWidth(90)
            di = QLineEdit("0"); di.setFixedWidth(50)
            self.steps.append(es); self.dirinv.append(di)
            g2.addWidget(es, i+1, 1); g2.addWidget(di, i+1, 2)
        lay.addLayout(g2)
        b = QPushButton("Send STEPS/DIRINV")
        b.clicked.connect(self.send_steps_dir)
        lay.addWidget(b)

        # EEPROM
        row = QHBoxLayout()
        bs = QPushButton("Save CFG (EEPROM)")
        bl = QPushButton("Load CFG (EEPROM)")
        bs.clicked.connect(lambda: self.send("SAVECFG"))
        bl.clicked.connect(lambda: self.send("LOADCFG"))
        row.addWidget(bs); row.addWidget(bl); row.addStretch()
        lay.addLayout(row)

        return w

    def tab_teach(self):
        w = QWidget()
        lay = QVBoxLayout(w)

        # Teach jog (same as control, independent)
        lay.addWidget(QLabel("Teach Jog:"))
        top = QHBoxLayout()
        top.addWidget(QLabel("Step (deg):"))
        self.t_step = QComboBox()
        self.t_step.addItems(["0.1","0.5","1.0","5.0","10.0"])
        self.t_step.setCurrentText("1.0")
        top.addWidget(self.t_step)
        top.addWidget(QLabel("Feed (deg/s):"))
        self.t_feed = QLineEdit("10"); self.t_feed.setFixedWidth(70)
        top.addWidget(self.t_feed)
        top.addStretch()
        lay.addLayout(top)

        g = QGridLayout()
        for i, name in enumerate(JOINT_NAMES):
            g.addWidget(QLabel(name), i, 0)
            bminus = QPushButton("−"); bplus = QPushButton("+")
            bminus.setFixedWidth(40); bplus.setFixedWidth(40)
            bminus.clicked.connect(lambda _, ax=i: self.teach_jog(ax, -1))
            bplus.clicked.connect(lambda _, ax=i: self.teach_jog(ax, +1))
            g.addWidget(bminus, i, 1); g.addWidget(bplus, i, 2)
        lay.addLayout(g)

        # Teach params
        row = QHBoxLayout()
        row.addWidget(QLabel("Feed (deg/s):"))
        self.t_wp_feed = QLineEdit("20"); self.t_wp_feed.setFixedWidth(70)
        row.addWidget(self.t_wp_feed)
        row.addStretch()
        lay.addLayout(row)

        # List + buttons
        self.wp_list = QListWidget()
        lay.addWidget(self.wp_list)

        row2 = QHBoxLayout()
        b_add = QPushButton("Add waypoint (robot pos)")
        b_add.clicked.connect(self.teach_add_waypoint)
        b_clr = QPushButton("Clear")
        b_clr.clicked.connect(self.teach_clear)
        b_play = QPushButton("Play")
        b_play.clicked.connect(self.teach_play)
        row2.addWidget(b_add); row2.addWidget(b_clr); row2.addWidget(b_play); row2.addStretch()
        lay.addLayout(row2)

        return w

    # ---------------- Serial ----------------
    def refresh_ports(self):
        self.port.clear()
        for p in serial.tools.list_ports.comports():
            self.port.addItem(p.device)

    def toggle_conn(self):
        if self.ser and self.ser.is_open:
            self.close()
        else:
            self.open()

    def open(self):
        p = self.port.currentText().strip()
        if not p:
            self.log_line("No port selected.")
            return
        try:
            self.ser = serial.Serial(p, 115200, timeout=0.05)
            self.timer.start(30)
            self.btn_conn.setText("Disconnect")
            self.log_line(f"Connected to {p}")
            self.pending_sync = True
        except Exception as e:
            self.log_line(f"Open error: {e}")

    def close(self):
        try:
            self.timer.stop()
            if self.ser:
                self.ser.close()
        except:
            pass
        self.ser = None
        self.btn_conn.setText("Connect")
        self.log_line("Disconnected.")

    def send(self, line: str):
        if not (self.ser and self.ser.is_open):
            self.log_line("Not connected.")
            return
        line = line.strip()
        if not line:
            return
        try:
            self.ser.write((line + "\n").encode("ascii"))
            self.log_line(f"> {line}")
        except Exception as e:
            self.log_line(f"TX error: {e}")

    def read_serial(self):
        if not (self.ser and self.ser.is_open):
            return
        try:
            data = self.ser.read(512)
            if not data:
                return
            text = data.decode(errors="ignore")
            for raw in text.splitlines():
                line = raw.strip()
                if not line:
                    continue
                self.log_line(f"< {line}")

                # READY handshake → sync
                if self.pending_sync and "READY" in line:
                    self.pending_sync = False
                    QTimer.singleShot(200, self.sync)
                    continue

                parts = line.split()
                if not parts:
                    continue
                cmd = parts[0]

                # State
                if cmd == "STATE" and len(parts) >= 2:
                    self.last_state = parts[1]

                # Config parse
                elif cmd == "BLEND" and len(parts) >= 2:
                    try:
                        self.blend.setText(f"{float(parts[1]):.3f}")
                    except:
                        pass  # ignora "BLEND START"
                elif cmd == "MOTION" and len(parts) >= 3:
                    self.maxspeed.setText(f"{float(parts[1]):.3f}")
                    self.maxaccel.setText(f"{float(parts[2]):.3f}")
                elif cmd == "MOTIONMODE" and len(parts) >= 2:
                    m = int(parts[1])
                    m = max(0, min(2, m))
                    self.profile.setCurrentIndex(m)
                elif cmd == "SMOOTHK" and len(parts) >= 2:
                    self.smoothk.setText(f"{float(parts[1]):.3f}")
                elif cmd == "JLIM" and len(parts) >= 4:
                    ax = int(parts[1]) - 1
                    if 0 <= ax < 3:
                        self.lim_min[ax].setText(f"{float(parts[2]):.3f}")
                        self.lim_max[ax].setText(f"{float(parts[3]):.3f}")
                elif cmd == "STEPS" and len(parts) >= 3:
                    ax = int(parts[1]) - 1
                    if 0 <= ax < 3:
                        self.steps[ax].setText(f"{float(parts[2]):.4f}")
                elif cmd == "DIRINV" and len(parts) >= 3:
                    ax = int(parts[1]) - 1
                    if 0 <= ax < 3:
                        self.dirinv[ax].setText(str(int(parts[2])))

                # JPOS for teach capture
                elif cmd == "JPOS" and len(parts) >= 4:
                    self.last_jpos = [float(parts[1]), float(parts[2]), float(parts[3])]
                    if self.pending_teach_capture:
                        self.pending_teach_capture = False
                        self._teach_add_wp_from_jpos()

                # STATUS response
                elif cmd == "OK:" and len(parts) >= 2 and parts[1] == "STATUS":
                    # STATUS lines are STATE ..., we already store last_state
                    if self.pending_teach_capture:
                        if self.last_state == "IDLE":
                            self.send("M114")
                        else:
                            self.pending_teach_capture = False
                            self.log_line("< Teach blocked: MOVING")
        except Exception as e:
            self.log_line(f"RX error: {e}")

    def sync(self):
        self.send("LOADCFG")
        self.send("REPORTCFG")
        self.send("STATUS")

    def log_line(self, s: str):
        self.log.append(s)
        self.log.moveCursor(self.log.textCursor().MoveOperation.End)

    # ---------------- Actions ----------------
    def jog(self, axis, direction):
        step = float(self.jog_step.currentText())
        feed = float(self.jog_feed.text())
        d = [0.0, 0.0, 0.0]
        d[axis] = step * direction
        self.send("JREL " + " ".join(f"{x:.3f}" for x in d) + f" F{feed:.3f}")

    def teach_jog(self, axis, direction):
        step = float(self.t_step.currentText())
        feed = float(self.t_feed.text())
        d = [0.0, 0.0, 0.0]
        d[axis] = step * direction
        self.send("JREL " + " ".join(f"{x:.3f}" for x in d) + f" F{feed:.3f}")

    def send_jmove(self):
        j = []
        for e in self.jmove_ed:
            try: j.append(float(e.text()))
            except: j.append(0.0)
        try: f = float(self.jmove_feed.text())
        except: f = 20.0
        self.send("JMOVE " + " ".join(f"{x:.3f}" for x in j) + f" F{f:.3f}")

    def send_blend(self):
        try: b = float(self.blend.text())
        except: b = 0.5
        self.send(f"BLEND {b:.3f}")

    def send_motion(self):
        try:
            s = float(self.maxspeed.text())
            a = float(self.maxaccel.text())
        except:
            return
        self.send(f"MOTION {s:.3f} {a:.3f}")

    def send_profile(self):
        mode = self.profile.currentIndex()
        ktxt = self.smoothk.text().strip()
        self.send(f"MOTIONMODE {mode}")
        if ktxt:
            try:
                k = float(ktxt)
                self.send(f"SMOOTHK {k:.3f}")
            except:
                pass

    def send_limits(self):
        for i in range(3):
            try:
                mn = float(self.lim_min[i].text())
                mx = float(self.lim_max[i].text())
            except:
                continue
            self.send(f"JLIM {i+1} {mn:.3f} {mx:.3f}")

    def send_steps_dir(self):
        for i in range(3):
            try:
                spd = float(self.steps[i].text())
            except:
                continue
            try:
                di = int(float(self.dirinv[i].text()))
            except:
                di = 0
            self.send(f"STEPS {i+1} {spd:.4f}")
            self.send(f"DIRINV {i+1} {1 if di else 0}")

    # ---------------- Teach ----------------
    def teach_add_waypoint(self):
        # Request STATUS first; if IDLE then capture via M114
        self.pending_teach_capture = True
        self.send("STATUS")

    def _teach_add_wp_from_jpos(self):
        try:
            feed = float(self.t_wp_feed.text())
        except:
            feed = 20.0
        wp = {"j": self.last_jpos[:], "feed": feed}
        self.teach_points.append(wp)
        idx = len(self.teach_points)
        j = wp["j"]
        self.wp_list.addItem(QListWidgetItem(
            f"{idx:02d}: J1={j[0]:.2f}  J2={j[1]:.2f}  J3={j[2]:.2f}  F={feed:.2f}"
        ))

    def teach_clear(self):
        self.teach_points = []
        self.wp_list.clear()

    def teach_play(self):
        for wp in self.teach_points:
            j = wp["j"]
            f = wp["feed"]
            self.send("JMOVE " + " ".join(f"{x:.3f}" for x in j) + f" F{f:.3f}")


if __name__ == "__main__":
    app = QApplication(sys.argv)
    win = RobotGUI()
    win.show()
    sys.exit(app.exec())
