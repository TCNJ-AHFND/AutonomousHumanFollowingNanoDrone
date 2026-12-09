"""Frame-to-frame tracking of people, and keeping a lock on the one selected person.

Handles the situations the follower runs into:
  * false positives     - a detection only becomes a person after `confirm_hits` matched frames
  * moving across view  - each track has a velocity; matching uses the predicted position
  * brief dropouts      - a lost target is kept ("COASTING") for `max_lost_s`, position predicted
  * leaving the view    - after that, its appearance is remembered for `reacquire_s`; a person
                          who reappears and looks the same gets the *same* target id back
  * look-alike objects  - weak detections may keep a far-away person, but a target that only
                          weak detections have kept for `max_weak_static_s` without moving is
                          dropped (a chair or bag the target walked past, not a person)
  * target recovery     - when the returning person is the only one in view, a looser
                          appearance match is enough (`lone_similarity`), and a track that
                          split off the target just before it was lost (within
                          `split_tolerance_s`) counts as the target coming back
  * other people        - a detection that looks different (gray-level appearance) cannot take
                          over a track, so one person's box is never handed to another
  * which person        - by default the target is the closest person (tallest box): someone
                          who is clearly closer (`closer_margin`) for `switch_after_s` becomes the
                          target ("SWITCHED"), and when the target is lost the closest person in
                          view is followed straight away. The margin and the delay stop the target
                          flipping between two people at about the same distance.
                          `follow_closest=False` keeps the first person instead: the target then
                          never switches on its own while it is remembered. `select_at()` lets the
                          operator pick a person explicitly; that choice holds until
                          `reset_target()` or until the chosen person is forgotten
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum

import cv2
import numpy as np

from .detector import Detection
from .smoothing import OneEuroFilter


class TrackState(str, Enum):
    TRACKING = "TRACKING"     # target detected in this frame
    COASTING = "COASTING"     # target briefly not detected; position is predicted
    SEARCHING = "SEARCHING"   # no target


@dataclass
class Track:
    id: int
    box: np.ndarray                 # smoothed x1, y1, x2, y2 (last measured)
    score: float                    # detector score of the last match
    first_seen: float = 0.0         # timestamps in seconds (source clock)
    last_seen: float = 0.0
    hits: int = 1                   # frames this track was matched
    misses: int = 0                 # consecutive frames without a match
    confirmed: bool = False
    score_ema: float = 0.0
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(2))   # centre px/s
    appearance: np.ndarray | None = None
    appearance_clean: bool = False  # learned from a view not cut off by the image edge
    box_filter: OneEuroFilter | None = field(default=None, repr=False)
    raw_box: np.ndarray | None = field(default=None, repr=False)   # last detection, unsmoothed
    weak_since: float | None = None   # start of the current run of weak-only matches
    weak_anchor: tuple[float, float] | None = None   # box centre when that run started

    @property
    def height(self) -> float:
        return float(self.box[3] - self.box[1])

    @property
    def center(self) -> tuple[float, float]:
        return float(self.box[0] + self.box[2]) / 2, float(self.box[1] + self.box[3]) / 2

    def predicted_box(self, t: float) -> np.ndarray:
        dt = min(max(t - self.last_seen, 0.0), 1.0)    # never extrapolate more than 1 s
        dx, dy = self.velocity * dt
        return self.box + np.array([dx, dy, dx, dy])


class PersonTracker:
    def __init__(self, confirm_hits: int = 3, max_lost_s: float = 1.5, reacquire_s: float = 5.0,
                 reacquire_similarity: float = 0.6, match_similarity: float = 0.5,
                 box_min_cutoff_hz: float | None = 0.7, box_beta: float = 0.02,
                 auto_select: bool = True, lone_similarity: float = 0.5,
                 split_tolerance_s: float = 0.3, max_weak_static_s: float = 2.0,
                 follow_closest: bool = True, closer_margin: float = 0.15,
                 switch_after_s: float = 0.5):
        self.confirm_hits = confirm_hits
        self.max_lost_s = max_lost_s
        self.reacquire_s = reacquire_s
        self.reacquire_similarity = reacquire_similarity   # to give a returning person the old id
        self.match_similarity = match_similarity           # below this, frame-to-frame matches are refused
        self.lone_similarity = lone_similarity             # re-acquire threshold when nobody else is in view
        self.split_tolerance_s = split_tolerance_s         # a track born this soon before the loss may be it
        self.max_weak_static_s = max_weak_static_s         # weak-only and not moving this long: not a person
        # Box smoothing (One Euro filter); box_min_cutoff_hz=None = raw boxes.
        self.box_min_cutoff_hz = box_min_cutoff_hz
        self.box_beta = box_beta
        self.auto_select = auto_select
        # Which person to follow: the closest one (switch when someone is this much taller in the
        # image, i.e. closer, for this long), or the first one locked onto.
        self.follow_closest = follow_closest
        self.closer_margin = closer_margin
        self.switch_after_s = switch_after_s
        self.reset()

    def reset(self) -> None:
        """Forget all tracks (keeps the settings)."""
        self.tracks: list[Track] = []
        self.target_id: int | None = None
        self.events: list[str] = []          # what happened to the target in the last update
        self._pending_events: list[str] = []  # from reset_target()/select_at() between updates
        self._next_id = 1
        # The forgotten target: (id, appearance, time it was last seen)
        self._memory: tuple[int, np.ndarray | None, float] | None = None
        self._t = 0.0
        self._pinned = False                               # the operator picked the target
        self._challenger: tuple[int, float] | None = None  # closer person: (track id, since when)

    # -- target ------------------------------------------------------------------------------

    @property
    def target(self) -> Track | None:
        return next((t for t in self.tracks if t.id == self.target_id), None)

    @property
    def state(self) -> TrackState:
        t = self.target
        if t is None:
            return TrackState.SEARCHING
        return TrackState.TRACKING if t.misses == 0 else TrackState.COASTING

    def reset_target(self) -> None:
        """Forget the selected person; the next confirmed person is picked automatically."""
        self.target_id, self._memory = None, None
        self._pinned, self._challenger = False, None
        self._pending_events.append("RESET")

    def select_at(self, x: float, y: float) -> bool:
        """Follow the confirmed person whose box contains (x, y) - e.g. a mouse click. The choice
        holds even if someone else is closer, until reset_target() or the person is forgotten."""
        hits = [t for t in self.tracks if t.confirmed and t.misses == 0
                and t.box[0] <= x <= t.box[2] and t.box[1] <= y <= t.box[3]]
        if not hits:
            return False
        chosen = min(hits, key=lambda t: (t.box[2] - t.box[0]) * (t.box[3] - t.box[1]))
        self._pinned, self._challenger = True, None
        if chosen.id != self.target_id:
            self.target_id, self._memory = chosen.id, None
            self._pending_events.append("SELECTED")
        return True

    # -- update ------------------------------------------------------------------------------

    def update(self, detections: list[Detection], frame: np.ndarray | None = None,
               t: float | None = None) -> Track | None:
        """`t` is the frame's timestamp in seconds (defaults to 0.1 s steps)."""
        self._t = t = self._t + 0.1 if t is None else t
        self.events, self._pending_events = self._pending_events, []
        gray = None
        if frame is not None:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        dets = [d for d in detections if d.accepted]
        apps = [_appearance(gray, d.box) for d in dets]
        width = gray.shape[1] if gray is not None else None
        clean = [width is not None and not _cut_off(d.box, width) for d in dets]

        # Greedy association against predicted positions, best match first. A detection that
        # does not look like the track (someone else walking past or in front) cannot take it.
        pairs = []
        for ti, tr in enumerate(self.tracks):
            for di, d in enumerate(dets):
                aff = _affinity(tr.predicted_box(t), d.box)
                if aff > 0 and _comparable(tr.box, d.box) and tr.appearance is not None \
                        and apps[di] is not None:
                    sim = similarity(tr.appearance, apps[di])
                    aff = 0.0 if sim < self.match_similarity else aff + 0.5 * (sim - self.match_similarity)
                pairs.append((aff, ti, di))
        pairs.sort(reverse=True)
        matched_tracks, unmatched = set(), set(range(len(dets)))
        for aff, ti, di in pairs:
            if aff <= 0 or ti in matched_tracks or di not in unmatched:
                continue
            self.tracks[ti].weak_since = None
            self._apply_match(self.tracks[ti], dets[di], apps[di], clean[di], t)
            matched_tracks.add(ti)
            unmatched.discard(di)

        # Second pass: confirmed tracks still unmatched may continue on a weak (low-score)
        # detection, e.g. a person far down a hallway. Weak detections never start a track.
        weak = [d for d in detections if d.weak]
        if weak:
            wapps = [_appearance(gray, d.box) for d in weak]
            wclean = [width is not None and not _cut_off(d.box, width) for d in weak]
            wpairs = []
            for ti, tr in enumerate(self.tracks):
                if ti in matched_tracks or not tr.confirmed:
                    continue
                for wi, d in enumerate(weak):
                    aff = _affinity(tr.predicted_box(t), d.box)
                    if aff > 0 and _comparable(tr.box, d.box) and tr.appearance is not None \
                            and wapps[wi] is not None:
                        if similarity(tr.appearance, wapps[wi]) < self.match_similarity:
                            aff = 0.0
                    wpairs.append((aff, ti, wi))
            used = set()
            for aff, ti, wi in sorted(wpairs, reverse=True):
                if aff <= 0 or ti in matched_tracks or wi in used:
                    continue
                tr = self.tracks[ti]
                if tr.weak_since is None:
                    tr.weak_since, tr.weak_anchor = t, tr.center
                elif t - tr.weak_since > self.max_weak_static_s and \
                        math.dist(weak[wi].center, tr.weak_anchor) < 0.25 * tr.height:
                    continue     # a static look-alike: let the track coast and be lost
                self._apply_match(tr, weak[wi], wapps[wi], wclean[wi], t)
                matched_tracks.add(ti)
                used.add(wi)

        for ti, tr in enumerate(self.tracks):
            if ti not in matched_tracks:
                tr.misses += 1
        # Tentative tracks die after 2 misses; confirmed ones survive `max_lost_s`.
        survivors = []
        for tr in self.tracks:
            alive = (t - tr.last_seen <= self.max_lost_s) if tr.confirmed else tr.misses <= 1
            if alive:
                survivors.append(tr)
            elif tr.id == self.target_id:
                self._memory = (tr.id, tr.appearance, tr.last_seen)
                self.target_id = None
                self.events.append("LOST")
        self.tracks = survivors

        for di in sorted(unmatched):
            d = dets[di]
            tr = Track(self._next_id, d.box.astype(float), d.score, first_seen=t, last_seen=t,
                       confirmed=self.confirm_hits <= 1, score_ema=d.score,
                       appearance=apps[di], appearance_clean=clean[di])
            if self.box_min_cutoff_hz is not None:
                tr.box_filter = OneEuroFilter(self.box_min_cutoff_hz, self.box_beta)
                tr.box_filter(tr.box, t)
            self._next_id += 1
            self.tracks.append(tr)

        self._choose_target(t)
        return self.target

    def _apply_match(self, tr: Track, d: Detection, app, app_clean: bool, t: float) -> None:
        dt = t - tr.last_seen
        old_center = np.array(tr.center)
        tr.raw_box = d.box.astype(float)
        tr.box = tr.box_filter(d.box, t) if tr.box_filter is not None else tr.raw_box.copy()
        if dt > 1e-3:
            v = (np.array(tr.center) - old_center) / dt
            tr.velocity = 0.5 * tr.velocity + 0.5 * v if tr.hits > 1 else v * 0.5
        tr.score, tr.hits, tr.misses, tr.last_seen = d.score, tr.hits + 1, 0, t
        tr.score_ema = 0.7 * tr.score_ema + 0.3 * d.score
        tr.confirmed = tr.confirmed or tr.hits >= self.confirm_hits
        if app is not None and d.height >= APPEARANCE_MIN_HEIGHT_PX:
            if tr.appearance is None or (app_clean and not tr.appearance_clean):
                # First view, or the first one not cut off by the image edge: take it as is.
                tr.appearance, tr.appearance_clean = app, app_clean
            elif tr.hits <= 2 * self.confirm_hits:
                # A new track (e.g. someone coming out from behind something): learn quickly.
                tr.appearance = 0.5 * tr.appearance + 0.5 * app
            elif app_clean and similarity(tr.appearance, app) >= self.reacquire_similarity:
                # Established: learn slowly, from clean views only, so a passer-by never blends in.
                tr.appearance = 0.85 * tr.appearance + 0.15 * app

    def _choose_target(self, t: float) -> None:
        if self._memory and t - self._memory[2] > self.reacquire_s:
            self._memory = None
        target = self.target

        # The target is missing (coasting or forgotten): does a person who appeared since then
        # look like it? People who were visible at the same time as the target are someone else.
        ref = None
        if target is not None and target.misses > 0:
            ref = (target.id, target.appearance, target.last_seen)
        elif target is None and self._memory is not None:
            ref = self._memory
        visible = [tr for tr in self.tracks if tr.confirmed and tr.misses == 0 and tr.id != self.target_id]
        if ref is None:
            candidates, needed = [], 1.0
        elif len(visible) == 1:
            # The only person in view: most likely the target coming back (or the same person split
            # into a new track). A looser appearance match is enough.
            candidates, needed = visible, min(self.lone_similarity, self.reacquire_similarity)
        else:
            candidates = [tr for tr in visible if tr.first_seen > ref[2] - self.split_tolerance_s]
            needed = self.reacquire_similarity
        if ref is not None and ref[1] is not None and candidates:
            best = max(candidates, key=lambda tr: similarity(ref[1], tr.appearance))
            if similarity(ref[1], best.appearance) >= needed:
                if target is not None:
                    self.tracks.remove(target)
                best.id = ref[0]                 # keep the id stable for logging/telemetry
                self.target_id, self._memory = best.id, None
                self.events.append("REACQUIRED")
                return

        if self._pinned and self.target is None and self._memory is None:
            self._pinned = False                 # the person the operator picked is forgotten
        if self.follow_closest and not self._pinned:
            if self.auto_select:
                self._follow_closest(t)
            return

        if self.target is None and self._memory is None and self.auto_select:
            confirmed = [tr for tr in self.tracks if tr.confirmed and tr.misses == 0]
            if confirmed:
                # Follow the closest (tallest-looking) person.
                self.target_id = max(confirmed, key=lambda tr: tr.height).id
                self.events.append("ACQUIRED")

    def _follow_closest(self, t: float) -> None:
        """Make the closest person (tallest box) the target. Someone else must look at least
        `closer_margin` taller than the target for `switch_after_s` before the target switches,
        so noisy boxes or two people side by side don't make it flip back and forth."""
        visible = [tr for tr in self.tracks if tr.confirmed and tr.misses == 0]
        target = self.target
        if target is None:
            # Don't wait for a lost target to come back: follow whoever is closest now.
            self._challenger = None
            if visible:
                self.target_id, self._memory = max(visible, key=lambda tr: tr.height).id, None
                self.events.append("ACQUIRED")
            return
        best = max((tr for tr in visible if tr.id != target.id), key=lambda tr: tr.height, default=None)
        if best is None or best.height <= target.height * (1.0 + self.closer_margin):
            self._challenger = None
            return
        if self._challenger is None or self._challenger[0] != best.id:
            self._challenger = (best.id, t)
        if t - self._challenger[1] >= self.switch_after_s:
            self.target_id, self._memory, self._challenger = best.id, None, None
            self.events.append("SWITCHED")

    def track_confidence(self, tr: Track | None, t: float | None = None) -> float:
        """0..1: detector score, how established the track is, and how long it has been unseen."""
        if tr is None:
            return 0.0
        t = self._t if t is None else t
        maturity = min(1.0, tr.hits / max(self.confirm_hits, 1))
        unseen = max(t - tr.last_seen, 0.0)
        return float(tr.score_ema * maturity * math.exp(-unseen / 0.5))


APPEARANCE_BANDS = ((0.05, 0.3), (0.3, 0.6), (0.6, 1.0))   # fractions of the box height
APPEARANCE_WEIGHTS = (1, 2, 1)                              # the torso tells people apart most
APPEARANCE_BINS = 8


def _appearance(gray: np.ndarray | None, box: np.ndarray) -> np.ndarray | None:
    """Gray-level histograms (8 bins) of three bands of the body: head and shoulders, torso,
    legs, from the middle half of the box width (less background). Works on the grayscale AI-deck
    camera too. Cheap, and enough to tell a returning person from a different one in simple
    scenes - not a re-identification network. In the simulator the same person scores >= 0.68
    (near/far, front/back, side) and a different person <= 0.48."""
    if gray is None:
        return None
    h, w = gray.shape
    x1, y1, x2, y2 = np.round(box).astype(int)
    x1, x2 = max(x1, 0), min(x2, w)
    y1, y2 = max(y1, 0), min(y2, h)
    if x2 - x1 < 4 or y2 - y1 < 8:
        return None
    mx = (x2 - x1) // 4
    patch = gray[y1:y2, x1 + mx:x2 - mx]
    ph = patch.shape[0]
    hists = []
    for lo, hi in APPEARANCE_BANDS:
        part = patch[int(lo * ph):max(int(hi * ph), int(lo * ph) + 1)]
        hist = cv2.calcHist([part], [0], None, [APPEARANCE_BINS], [0, 256]).ravel()
        hists.append(hist / max(hist.sum(), 1.0))
    return np.concatenate(hists).astype(np.float32)


APPEARANCE_MIN_HEIGHT_PX = 48   # smaller boxes: too few pixels for the histograms to be trusted


def _comparable(a: np.ndarray, b: np.ndarray) -> bool:
    """Both boxes are big enough to compare appearance (far-away people are matched on position)."""
    return min(a[3] - a[1], b[3] - b[1]) >= APPEARANCE_MIN_HEIGHT_PX


def _cut_off(box: np.ndarray, width: int, margin: float = 3.0) -> bool:
    return box[0] <= margin or box[2] >= width - margin


def similarity(a: np.ndarray | None, b: np.ndarray | None) -> float:
    """1 = identical histograms, 0 = nothing in common (1 - Bhattacharyya distance)."""
    if a is None or b is None:
        return 0.0
    n = APPEARANCE_BINS
    d = [cv2.compareHist(a[i * n:(i + 1) * n], b[i * n:(i + 1) * n], cv2.HISTCMP_BHATTACHARYYA)
         for i in range(len(APPEARANCE_BANDS))]
    return float(1.0 - np.average(d, weights=APPEARANCE_WEIGHTS))


def _affinity(a: np.ndarray, b: np.ndarray) -> float:
    """IoU, falling back to centre distance for small/fast boxes whose IoU is zero. 0 = no match."""
    iw = min(a[2], b[2]) - max(a[0], b[0])
    ih = min(a[3], b[3]) - max(a[1], b[1])
    inter = max(iw, 0) * max(ih, 0)
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    iou = inter / union if union > 0 else 0.0
    if iou > 0.1:
        return 1.0 + iou
    ha, hb = max(a[3] - a[1], 1.0), max(b[3] - b[1], 1.0)
    if max(ha, hb) / min(ha, hb) > 2.0:
        return 0.0
    size = max(ha, hb)
    dist = np.hypot((a[0] + a[2] - b[0] - b[2]) / 2, (a[1] + a[3] - b[1] - b[3]) / 2)
    return max(0.0, 1.0 - dist / (0.75 * size))
