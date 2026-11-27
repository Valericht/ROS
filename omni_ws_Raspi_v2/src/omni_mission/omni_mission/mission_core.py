"""R-R13/R-R14 v2: mesin status misi (Mealy, murni) berbasis hold, tanpa ROS, tanpa Nav2.

Alur (DESIGN §2.3): IDLE -> TRAVEL -> (hold di WP visi) FIND_BOX -> ALIGN -> GRIP -> RELEASE -> TRAVEL ...
Rute tetap dijalankan ESP; Pi hanya mengirim `vel` saat hold dan memutuskan grip/release.
Bila `hold` turun (ESP release implisit 8 s / rute lanjut) dari FIND_BOX/ALIGN/GRIP, FSM kembali ke TRAVEL.
Node menjalankan Command yang dikembalikan lalu mengisi Inputs berikutnya."""
from dataclasses import dataclass
from enum import Enum
from typing import Optional, Tuple


class S(str, Enum):
    IDLE = 'IDLE'
    TRAVEL = 'TRAVEL'          # rute berjalan di ESP; pantau status
    FIND_BOX = 'FIND_BOX'      # hold: kumpulkan /box/tracks stabil
    ALIGN = 'ALIGN'            # servo PI 20 Hz -> /cmd_vel
    GRIP = 'GRIP'              # grip=true, tunggu gp==1
    RELEASE = 'RELEASE'        # ap=0, unmask, release_hold
    ABORT = 'ABORT'            # error/keamanan; butuh re-arm
    DONE = 'DONE'              # rute selesai


class Cmd(str, Enum):
    NONE = 'NONE'
    START_ROUTE = 'START_ROUTE'     # data: rute 0..3
    START_ALIGN = 'START_ALIGN'     # node: ap=1, mask kotak, mulai servo
    GRIP_ON = 'GRIP_ON'             # node: kirim grip=true
    RELEASE_HOLD = 'RELEASE_HOLD'   # node: ap=0, unmask, release_hold
    STOP = 'STOP'                   # node: stop, nol, ap=0, unmask, disarm


@dataclass
class Inputs:
    now: float
    armed: bool = False
    status_ok: bool = True              # link_ok && pv_ok && !safety_trip (status segar)
    hold: bool = False                  # status.hold (ESP menerima vel)
    nav_phase: int = 0                  # status.nav_phase (0..5)
    wp_id: int = 0                      # status.wp_id
    arrival_seq: int = 0                # status.arrival_seq
    target_stable: bool = False         # ada track kotak stabil segar di /box/tracks
    align: str = 'idle'                 # idle | running | lost | converged | failed
    align_reason: str = ''
    gripper_on: Optional[bool] = None   # status.gripper (gp)


@dataclass
class MissionParams:
    find_box_timeout_s: float = 8.0     # PRD S4/S5: tanpa track stabil -> release (skip)
    grip_settle_s: float = 0.5          # firmware menunggu gripper (config.h)
    grip_timeout_s: float = 3.0         # gp tak aktif -> ABORT (AGENTS §7.6)
    release_timeout_s: float = 12.0     # > 8 s release implisit ESP; lewat ini -> ABORT
    done_stable_s: float = 1.0          # nav_phase==0 stabil -> DONE
    vision_wp_ids: Tuple[int, ...] = () # kosong = terima semua hold (ESP hanya hold di WP vision)


@dataclass
class Step:
    state: S
    cmd: Cmd = Cmd.NONE
    data: object = None
    reason: str = ''


class MissionFSM:
    def __init__(self, p: MissionParams):
        self.p = p
        self.state = S.IDLE
        self.reason = ''
        self.route = 0
        self._t_state = 0.0
        self._t_zero = 0.0
        self._seen_activity = False

    # ---------------------------------------------------------------- util
    def _go(self, st: S, now: float) -> None:
        self.state, self._t_state = st, now

    def _accept_hold(self, i: Inputs) -> bool:
        if not i.hold:
            return False
        return (not self.p.vision_wp_ids) or (i.wp_id in self.p.vision_wp_ids)

    def start(self, now: float, route: int = 0) -> Step:
        self.route = int(route)
        self.reason = ''
        self._seen_activity = False
        self._t_zero = now
        self._go(S.TRAVEL, now)
        return Step(S.TRAVEL, Cmd.START_ROUTE, int(route))

    def abort(self, now: float, reason: str = 'dibatalkan operator') -> Step:
        if self.state in (S.IDLE, S.ABORT, S.DONE):
            return Step(self.state, reason=self.reason)
        self.reason = reason
        self._go(S.ABORT, now)
        return Step(S.ABORT, Cmd.STOP, reason=reason)

    # ---------------------------------------------------------------- inti
    def tick(self, i: Inputs) -> Step:
        now = i.now
        if self.state in (S.IDLE, S.DONE, S.ABORT):
            return Step(self.state, reason=self.reason)
        if not i.armed:
            return self.abort(now, 'keamanan: belum di-arm / di-disarm')
        if not i.status_ok:
            return self.abort(now, 'keamanan: link/pv/trip tidak valid')

        if self.state == S.TRAVEL:
            return self._tick_travel(i, now)
        if self.state == S.FIND_BOX:
            return self._tick_find(i, now)
        if self.state == S.ALIGN:
            return self._tick_align(i, now)
        if self.state == S.GRIP:
            return self._tick_grip(i, now)
        if self.state == S.RELEASE:
            return self._tick_release(i, now)
        return Step(self.state)

    def _tick_travel(self, i: Inputs, now: float) -> Step:
        if self._accept_hold(i):
            self._go(S.FIND_BOX, now)
            return Step(S.FIND_BOX)
        if i.nav_phase != 0 or i.wp_id != 0 or i.hold:
            self._seen_activity, self._t_zero = True, now
        elif self._seen_activity and now - self._t_zero >= self.p.done_stable_s:
            self.reason = 'rute selesai'
            self._go(S.DONE, now)
            return Step(S.DONE)
        return Step(S.TRAVEL)

    def _tick_find(self, i: Inputs, now: float) -> Step:
        if not i.hold:                                   # hold turun -> rute lanjut
            self._go(S.TRAVEL, now)
            return Step(S.TRAVEL)
        if i.target_stable:
            self._go(S.ALIGN, now)
            return Step(S.ALIGN, Cmd.START_ALIGN)
        if now - self._t_state > self.p.find_box_timeout_s:
            self.reason = 'kotak tidak ditemukan (timeout) -> skip'
            self._go(S.RELEASE, now)
            return Step(S.RELEASE, Cmd.RELEASE_HOLD, reason=self.reason)
        return Step(S.FIND_BOX)

    def _tick_align(self, i: Inputs, now: float) -> Step:
        if not i.hold:
            self._go(S.TRAVEL, now)
            return Step(S.TRAVEL)
        if i.align == 'converged':
            self._go(S.GRIP, now)
            return Step(S.GRIP, Cmd.GRIP_ON)
        if i.align == 'failed':
            self.reason = f'align gagal: {i.align_reason or "tak diketahui"}'
            self._go(S.FIND_BOX, now)                    # cari ulang; hold membatasi 8 s
            return Step(S.FIND_BOX)
        return Step(S.ALIGN)

    def _tick_grip(self, i: Inputs, now: float) -> Step:
        if not i.hold:
            self._go(S.TRAVEL, now)
            return Step(S.TRAVEL)
        if now - self._t_state >= self.p.grip_settle_s and i.gripper_on:
            self._go(S.RELEASE, now)
            return Step(S.RELEASE, Cmd.RELEASE_HOLD)
        if now - self._t_state > self.p.grip_timeout_s:
            self.reason = 'gripper tidak terverifikasi -> abort'
            self._go(S.ABORT, now)
            return Step(S.ABORT, Cmd.STOP, reason=self.reason)
        return Step(S.GRIP)

    def _tick_release(self, i: Inputs, now: float) -> Step:
        if not i.hold:                                   # release berhasil -> rute lanjut
            self._go(S.TRAVEL, now)
            return Step(S.TRAVEL)
        if now - self._t_state > self.p.release_timeout_s:
            self.reason = 'hold tidak lepas setelah release -> abort'
            self._go(S.ABORT, now)
            return Step(S.ABORT, Cmd.STOP, reason=self.reason)
        return Step(S.RELEASE)


class SafetyLatch:
    """R-R14 v2: mission menolak goal sampai operator ~/arm. Disarm bila trip, link putus, atau pv salah.
    Tidak memakai ros_mode (mode ROS bukan jalur normal v2). `resume` TIDAK pernah dipanggil otomatis."""

    def __init__(self):
        self.armed = False
        self.reason = 'belum di-arm oleh operator'

    def arm(self) -> None:
        self.armed, self.reason = True, ''

    def disarm(self, reason: str) -> None:
        self.armed, self.reason = False, reason

    def on_status(self, link_ok: bool, pv_ok: bool, safety_trip: bool) -> bool:
        """Kembalikan True bila baru saja jatuh (perlu membatalkan misi)."""
        if not self.armed:
            return False
        if safety_trip or (not link_ok) or (not pv_ok):
            self.armed = False
            self.reason = ('pengaman trip' if safety_trip else
                           'link serial putus' if not link_ok else 'versi protokol (pv) tidak cocok')
            return True
        return False

    def on_estop(self) -> None:
        self.armed, self.reason = False, '/estop'
