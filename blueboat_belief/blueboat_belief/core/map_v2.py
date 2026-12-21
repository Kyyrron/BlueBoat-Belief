"""Map v2: the calibrated certainty of a contact from its looks (docs/MATH.md §9.11).

Port of session 39's reference rule (``v2_design_39/map_v2/rule.py``, spec ``map_v2_spec.md``). Pure: numpy and
the standard library; the parameter file is read once, at setup (``load_params``). The tables are data, fitted on
the E4 development missions; nothing here is tuned.

For one contact, over Belief's own looks (one per sector episode, closed on a sector change, the look timeout or a
new epoch; MATH §9):

* class before a look = argmax of the Dirichlet counts (alpha0 + sum of q_best of the earlier detected looks, by
  their class); the first look takes its own class.  kind = "other" for debris, else "target".  shape: box
  (period 90 deg), long (180 deg) or round (no period).
* first look:  L = first[sea|kind](q0)  (piecewise-linear knots, the logit of the isotonic share real).
* each later look, with band (ground range < 8, 8-14, 14-20, >= 20 m), rel (``same`` if the look bearing folded with
  the shape's period lies within a quarter period of an earlier counted, closed look; ``new`` otherwise; ``any`` for
  round shapes) and qbin (edges 0.05 / 0.2 / 0.5 / 0.8):
    detected                        L += det[sea|kind|shape|rel|band][qbin]
    covered with PD* > 0, closed    L += miss[sea|kind|shape|rel|band]
  with the fallback key order: full, ``...|rel|*``, ``...|*|*``, ``sea|kind|*|*|*``.
* L is clamped to +-12; certainty = calib[sea|kind](L) (isotonic, piecewise linear), kind = the class now.

A look *counts* when it is detected, or covered with PD* > 0.
"""

from __future__ import annotations

import hashlib
import json
import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

PARAMS_VERSION = "map_v2/1"
SHAPE = {"concrete_block": "box", "trap_pot": "box", "plastic_box": "box",
         "pipe_steel": "long", "drum_200l": "long", "debris": "long",
         "tire_car": "round", "net_bundle": "round"}
PERIOD = {"box": 90.0, "long": 180.0, "round": None}
RANGE_EDGES = (8.0, 14.0, 20.0)
Q_EDGES = (0.05, 0.2, 0.5, 0.8)
L_CLAMP = 12.0
SEAS = ("harbour_chop", "field_matched")
KIND_TARGET = 0
KIND_OTHER = 1
KIND_NAMES = ("target", "other")


# ------------------------------------------------------------------------------------------------ helpers
def sigmoid(L: float) -> float:
    if L >= 0:
        return 1.0 / (1.0 + math.exp(-L))
    e = math.exp(L)
    return e / (1.0 + e)


def band_of(r: Optional[float]) -> int:
    if r is None or not math.isfinite(r):
        return 1
    return int(np.searchsorted(RANGE_EDGES, r, side="right"))


def qbin_of(q: float) -> int:
    return int(np.searchsorted(Q_EDGES, q, side="right"))


def kind_of(cls: str) -> str:
    return "other" if cls == "debris" else "target"


def shape_of(cls: str) -> str:
    return SHAPE.get(cls, "round")


def folded_diff(a: float, b: float, period: float) -> float:
    d = (a - b) % period
    return min(d, period - d)


def relation(b: Optional[float], prior_bearings: Sequence[float], shape: str) -> str:
    P = PERIOD[shape]
    if P is None:
        return "any"
    if b is None or not math.isfinite(b) or not prior_bearings:
        return "same"
    d = min(folded_diff(b, pb, P) for pb in prior_bearings)
    return "same" if d < P / 4.0 else "new"


# Look access: Belief's ``Look`` objects, or the replay tools' dicts (short keys)
_ATTR = {"cr": "creation", "det": "detected", "cov": "covered", "pd": "pd_best", "q": "q_best",
         "cls": "class_idx", "r": "range_m", "b": "bearing_deg", "open": "open"}


def _get(look: Any, k: str, default: Any = None) -> Any:
    if isinstance(look, dict):
        return look.get(k, default)
    return getattr(look, _ATTR[k], default)


def _num(v: Any) -> Optional[float]:
    if v is None:
        return None
    v = float(v)
    return v if math.isfinite(v) else None


def look_counted(look: Any) -> bool:
    """Detected, or covered with PD* > 0."""
    return bool(_get(look, "det")) or (bool(_get(look, "cov")) and float(_get(look, "pd") or 0.0) > 0.0)


# ------------------------------------------------------------------------------------------------ parameters
def check_params(p: Dict[str, Any]) -> None:
    """Raise ValueError if the parameter document lacks what the rule reads."""
    if p.get("version") != PARAMS_VERSION:
        raise ValueError(f"map v2 params: version {p.get('version')!r}, expected {PARAMS_VERSION!r}")
    for k in ("first", "det", "miss", "calib"):
        if not isinstance(p.get(k), dict) or not p[k]:
            raise ValueError(f"map v2 params: table {k!r} missing or empty")
    if tuple(p.get("q_edges", Q_EDGES)) != Q_EDGES or tuple(p.get("range_edges", RANGE_EDGES)) != RANGE_EDGES:
        raise ValueError("map v2 params: q_edges / range_edges differ from the rule's")
    for sea in SEAS:
        for kind in KIND_NAMES:
            for t in ("first", "calib"):
                kn = p[t].get(f"{sea}|{kind}")
                if not kn or len(kn.get("x", [])) != len(kn.get("y", [])) or len(kn["x"]) < 2:
                    raise ValueError(f"map v2 params: {t}[{sea}|{kind}] missing or malformed")


def load_params(path: str) -> Tuple[Dict[str, Any], str]:
    """(params, sha256 of the file's bytes). Read once, at setup."""
    with open(path, "rb") as fh:
        raw = fh.read()
    p = json.loads(raw.decode("utf-8"))
    check_params(p)
    return p, hashlib.sha256(raw).hexdigest()


def _lookup(tab: Dict[str, Any], sea: str, kind: str, shape: str, rel: str, band: int) -> Any:
    for key in (f"{sea}|{kind}|{shape}|{rel}|{band}", f"{sea}|{kind}|{shape}|{rel}|*", f"{sea}|{kind}|{shape}|*|*",
                f"{sea}|{kind}|*|*|*"):
        if key in tab:
            return tab[key]
    raise KeyError(f"no map v2 table entry for {sea}|{kind}|{shape}|{rel}|{band}")


def interp_knots(knots: Dict[str, Sequence[float]], x: float) -> float:
    return float(np.interp(x, knots["x"], knots["y"]))


# ------------------------------------------------------------------------------------------------ the rule
def look_features(looks: Sequence[Any], class_names: Sequence[str], alpha0: float = 1.0) -> List[dict]:
    """Per look: kind, shape, rel, band, qbin, det, counted, open (MATH §9.11.2)."""
    alpha = np.full(len(class_names), alpha0, float)
    prior_b: List[float] = []
    out = []
    for i, lk in enumerate(looks):
        det = bool(_get(lk, "det"))
        q = float(_get(lk, "q") or 0.0)
        ci = _get(lk, "cls")
        cls_idx = int(ci) if ci is not None else -1
        if i == 0:
            cname = class_names[cls_idx] if cls_idx >= 0 else "trap_pot"
        else:
            cname = class_names[int(np.argmax(alpha))]
        shape = shape_of(cname)
        b, r = _num(_get(lk, "b")), _num(_get(lk, "r"))
        is_open = bool(_get(lk, "open", False))
        counted = look_counted(lk)
        out.append({"i": i, "kind": kind_of(cname), "shape": shape, "cls_before": cname,
                    "rel": relation(b, prior_b, shape) if i else "first", "band": band_of(r),
                    "qbin": qbin_of(q) if det else None, "q": q, "det": det, "counted": counted, "open": is_open})
        if det and cls_idx >= 0:
            alpha[cls_idx] += q
        if counted and not is_open and b is not None:
            prior_b.append(b)
    return out


def certainty(looks: Sequence[Any], sea: str, params: Dict[str, Any], class_names: Sequence[str]) -> Dict[str, Any]:
    """Map v2 for one contact: {"L": raw log-odds (clamped), "cert": calibrated certainty, "kind", "class"}."""
    alpha0 = float(params.get("alpha0", 1.0))
    feats = look_features(looks, class_names, alpha0)
    if not feats:
        return {"L": -L_CLAMP, "cert": 0.0, "kind": "target", "class": None}
    f0 = feats[0]
    L = interp_knots(params["first"][f"{sea}|{f0['kind']}"], f0["q"])
    for f in feats[1:]:
        if f["det"]:
            L += _lookup(params["det"], sea, f["kind"], f["shape"], f["rel"], f["band"])[f["qbin"]]
        elif f["counted"] and not f["open"]:
            L += _lookup(params["miss"], sea, f["kind"], f["shape"], f["rel"], f["band"])
    L = min(max(L, -L_CLAMP), L_CLAMP)
    alpha = np.full(len(class_names), alpha0, float)
    for lk in looks:
        ci = _get(lk, "cls")
        if _get(lk, "det") and ci is not None and int(ci) >= 0:
            alpha[int(ci)] += float(_get(lk, "q"))
    cname = class_names[int(np.argmax(alpha))]
    kind = kind_of(cname)
    cal = params.get("calib", {}).get(f"{sea}|{kind}")
    cert = interp_knots(cal, L) if cal else sigmoid(L)
    return {"L": L, "cert": cert, "kind": kind, "class": cname}
