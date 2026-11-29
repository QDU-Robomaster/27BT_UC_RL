#!/usr/bin/env python3
"""Fit and persist the map -> official decision-coordinate similarity transform.

Input pairs use stable physical tunnel IDs. Map coordinates are measured in the
Nav2 map frame; decision coordinates are loaded from the project's six-tunnel
geometry file. Both directions are persisted and the command fails unless every
point and every leave-one-out fold is within explicitly supplied limits.

This tool deliberately has no team parameter. The returned matrix is the same
for red and blue. Team-specific semantic views belong to a separate layer.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import statistics
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Sequence

import yaml

SCHEMA = "rm2027-map-decision-calibration-v1"
PAIRS_SCHEMA = "rm2027-map-tunnel-centers-v1"
EXPECTED_TUNNELS = 6


class CalibrationError(ValueError):
    """Raised when calibration input or geometry violates the contract."""


@dataclass(frozen=True)
class PointPair:
    physical_id: str
    tunnel_name: str
    map_xy: tuple[float, float]
    decision_xy: tuple[float, float]


@dataclass(frozen=True)
class Similarity:
    scale: float
    rotation_rad: float
    tx: float
    ty: float

    def apply(self, point: Sequence[float]) -> tuple[float, float]:
        c = self.scale * math.cos(self.rotation_rad)
        s = self.scale * math.sin(self.rotation_rad)
        x, y = point
        return (c * x - s * y + self.tx, s * x + c * y + self.ty)

    def matrix(self) -> list[list[float]]:
        c = self.scale * math.cos(self.rotation_rad)
        s = self.scale * math.sin(self.rotation_rad)
        return [[c, -s, self.tx], [s, c, self.ty], [0.0, 0.0, 1.0]]

    def inverse(self) -> "Similarity":
        if not math.isfinite(self.scale) or self.scale <= 0.0:
            raise CalibrationError("similarity scale must be positive and finite")
        c = self.scale * math.cos(self.rotation_rad)
        s = self.scale * math.sin(self.rotation_rad)
        inv_scale_sq = 1.0 / (c * c + s * s)
        inv_c = c * inv_scale_sq
        inv_s = -s * inv_scale_sq
        return Similarity(
            scale=1.0 / self.scale,
            rotation_rad=-self.rotation_rad,
            tx=-(inv_c * self.tx - inv_s * self.ty),
            ty=-(inv_s * self.tx + inv_c * self.ty),
        )


def _finite_pair(value: Any, label: str) -> tuple[float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise CalibrationError(f"{label} must be a two-element coordinate")
    result: list[float] = []
    for item in value:
        if isinstance(item, bool) or not isinstance(item, (int, float)):
            raise CalibrationError(f"{label} contains a non-numeric coordinate")
        number = float(item)
        if not math.isfinite(number):
            raise CalibrationError(f"{label} contains a non-finite coordinate")
        result.append(number)
    return (result[0], result[1])


def _load_yaml(path: Path) -> dict[str, Any]:
    try:
        with path.open("r", encoding="utf-8") as stream:
            document = yaml.safe_load(stream)
    except OSError as exc:
        raise CalibrationError(f"cannot read {path}: {exc}") from exc
    except yaml.YAMLError as exc:
        raise CalibrationError(f"invalid YAML in {path}: {exc}") from exc
    if not isinstance(document, dict):
        raise CalibrationError(f"{path} must contain a YAML mapping")
    return document


def load_decision_tunnels(path: Path) -> dict[str, tuple[float, float]]:
    document = _load_yaml(path)
    tunnels = document.get("tunnels")
    if not isinstance(tunnels, list):
        raise CalibrationError(f"{path} must contain a tunnels sequence")
    result: dict[str, tuple[float, float]] = {}
    for index, entry in enumerate(tunnels):
        if not isinstance(entry, dict):
            raise CalibrationError(f"tunnels[{index}] must be a mapping")
        name = entry.get("name")
        if not isinstance(name, str) or not name:
            raise CalibrationError(f"tunnels[{index}].name must be a non-empty string")
        if name in result:
            raise CalibrationError(f"duplicate decision tunnel name: {name}")
        result[name] = _finite_pair(entry.get("center"), f"tunnels[{index}].center")
    if len(result) != EXPECTED_TUNNELS:
        raise CalibrationError(
            f"expected exactly {EXPECTED_TUNNELS} decision tunnels, found {len(result)}"
        )
    return result


def load_pairs(path: Path, decision_tunnels: dict[str, tuple[float, float]]) -> list[PointPair]:
    document = _load_yaml(path)
    if document.get("schema") != PAIRS_SCHEMA:
        raise CalibrationError(f"schema must be {PAIRS_SCHEMA!r}")
    entries = document.get("pairs")
    if not isinstance(entries, list):
        raise CalibrationError("pairs must be a YAML sequence")
    if len(entries) != EXPECTED_TUNNELS:
        raise CalibrationError(
            f"expected exactly {EXPECTED_TUNNELS} tunnel pairs, found {len(entries)}"
        )

    physical_ids: set[str] = set()
    tunnel_names: set[str] = set()
    result: list[PointPair] = []
    for index, entry in enumerate(entries):
        if not isinstance(entry, dict):
            raise CalibrationError(f"pairs[{index}] must be a mapping")
        physical_id = entry.get("physical_id")
        tunnel_name = entry.get("decision_tunnel")
        if isinstance(physical_id, int) and not isinstance(physical_id, bool):
            physical_id = str(physical_id)
        if not isinstance(physical_id, str) or not physical_id.strip():
            raise CalibrationError(f"pairs[{index}].physical_id must be non-empty")
        physical_id = physical_id.strip()
        if physical_id in physical_ids:
            raise CalibrationError(f"duplicate physical_id: {physical_id}")
        physical_ids.add(physical_id)
        if not isinstance(tunnel_name, str) or tunnel_name not in decision_tunnels:
            raise CalibrationError(
                f"pairs[{index}].decision_tunnel is not in the six-tunnel geometry: {tunnel_name!r}"
            )
        if tunnel_name in tunnel_names:
            raise CalibrationError(f"duplicate decision_tunnel mapping: {tunnel_name}")
        tunnel_names.add(tunnel_name)
        map_xy = _finite_pair(entry.get("map_center"), f"pairs[{index}].map_center")
        result.append(PointPair(physical_id, tunnel_name, map_xy, decision_tunnels[tunnel_name]))

    missing = set(decision_tunnels) - tunnel_names
    if missing:
        raise CalibrationError("missing decision tunnels: " + ", ".join(sorted(missing)))
    return result


def fit_similarity(points: Iterable[PointPair], *, model: str = "similarity") -> Similarity:
    if model not in {"similarity", "rigid"}:
        raise CalibrationError("model must be 'similarity' or 'rigid'")
    rows = list(points)
    if len(rows) < 3:
        raise CalibrationError("at least three paired points are required")

    mean_x = sum(p.map_xy[0] for p in rows) / len(rows)
    mean_y = sum(p.map_xy[1] for p in rows) / len(rows)
    mean_u = sum(p.decision_xy[0] for p in rows) / len(rows)
    mean_v = sum(p.decision_xy[1] for p in rows) / len(rows)

    denominator = 0.0
    numerator_real = 0.0
    numerator_imag = 0.0
    for pair in rows:
        x = pair.map_xy[0] - mean_x
        y = pair.map_xy[1] - mean_y
        u = pair.decision_xy[0] - mean_u
        v = pair.decision_xy[1] - mean_v
        denominator += x * x + y * y
        # c = sum(conj(z) * w) / sum(conj(z) * z), z=map point, w=decision point.
        numerator_real += x * u + y * v
        numerator_imag += x * v - y * u
    if denominator <= 1e-18:
        raise CalibrationError("map tunnel centers are degenerate or coincident")

    c_real = numerator_real / denominator
    c_imag = numerator_imag / denominator
    fitted_scale = math.hypot(c_real, c_imag)
    if fitted_scale <= 1e-15:
        raise CalibrationError("fitted similarity has zero scale")
    if model == "rigid":
        c_real /= fitted_scale
        c_imag /= fitted_scale
        fitted_scale = 1.0

    tx = mean_u - (c_real * mean_x - c_imag * mean_y)
    ty = mean_v - (c_imag * mean_x + c_real * mean_y)
    return Similarity(
        scale=fitted_scale,
        rotation_rad=math.atan2(c_imag, c_real),
        tx=tx,
        ty=ty,
    )


def residuals(points: Iterable[PointPair], transform: Similarity) -> list[dict[str, Any]]:
    result: list[dict[str, Any]] = []
    for pair in points:
        fitted = transform.apply(pair.map_xy)
        dx = fitted[0] - pair.decision_xy[0]
        dy = fitted[1] - pair.decision_xy[1]
        result.append(
            {
                "physical_id": pair.physical_id,
                "decision_tunnel": pair.tunnel_name,
                "map_center": list(pair.map_xy),
                "decision_center": list(pair.decision_xy),
                "decision_fit": [fitted[0], fitted[1]],
                "residual_m": math.hypot(dx, dy),
                "residual_xy_m": [dx, dy],
            }
        )
    return result


def leave_one_out(points: Sequence[PointPair], *, model: str) -> list[dict[str, Any]]:
    result: list[dict[str, Any]] = []
    if len(points) < 4:
        raise CalibrationError("leave-one-out validation requires at least four points")
    for held_index, held in enumerate(points):
        training = [point for index, point in enumerate(points) if index != held_index]
        fold = fit_similarity(training, model=model)
        fitted = fold.apply(held.map_xy)
        dx = fitted[0] - held.decision_xy[0]
        dy = fitted[1] - held.decision_xy[1]
        result.append(
            {
                "physical_id": held.physical_id,
                "decision_tunnel": held.tunnel_name,
                "decision_fit": [fitted[0], fitted[1]],
                "residual_m": math.hypot(dx, dy),
                "residual_xy_m": [dx, dy],
            }
        )
    return result


def summarize_residuals(rows: Sequence[dict[str, Any]]) -> dict[str, float]:
    values = [float(row["residual_m"]) for row in rows]
    return {
        "max_m": max(values),
        "rms_m": math.sqrt(sum(value * value for value in values) / len(values)),
        "mean_m": statistics.fmean(values),
    }


def build_document(
    pairs: Sequence[PointPair],
    transform: Similarity,
    *,
    model: str,
    max_point_residual_m: float,
    max_loo_residual_m: float,
) -> dict[str, Any]:
    point_rows = residuals(pairs, transform)
    loo_rows = leave_one_out(pairs, model=model)
    point_summary = summarize_residuals(point_rows)
    loo_summary = summarize_residuals(loo_rows)
    approved = (
        point_summary["max_m"] <= max_point_residual_m
        and loo_summary["max_m"] <= max_loo_residual_m
    )
    return {
        "schema": SCHEMA,
        "frames": {
            "source": "map",
            "target": "decision",
            "forward": "target = T_decision_from_map * source",
            "inverse": "source = inverse(T_decision_from_map) * target",
        },
        "team_independent": True,
        "model": model,
        "transform": {
            "scale": transform.scale,
            "rotation_deg": math.degrees(transform.rotation_rad),
            "translation": [transform.tx, transform.ty],
            "T_decision_from_map": transform.matrix(),
            "T_map_from_decision": transform.inverse().matrix(),
        },
        "fit": {
            "point_count": len(pairs),
            "point_residuals": point_summary,
            "leave_one_out_residuals": loo_summary,
            "max_point_residual_m": max_point_residual_m,
            "max_loo_residual_m": max_loo_residual_m,
            "approved": approved,
        },
        "points": point_rows,
        "leave_one_out": loo_rows,
    }


def _atomic_write(path: Path, document: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    text = yaml.safe_dump(document, sort_keys=False, allow_unicode=True)
    fd, temporary_name = tempfile.mkstemp(prefix=path.name + '.', dir=path.parent, text=True)
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as stream:
            stream.write(text)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary_name, path)
    except Exception:
        try:
            os.unlink(temporary_name)
        except OSError:
            pass
        raise


def emit_template(tunnels_path: Path, output_path: Path) -> None:
    pairs = []
    for name in load_decision_tunnels(tunnels_path):
        pairs.append(
            {
                "physical_id": None,
                "decision_tunnel": name,
                "map_center": [None, None],
            }
        )
    text = yaml.safe_dump(
        {
            "schema": PAIRS_SCHEMA,
            "pairs": pairs,
            "instructions": "Fill every physical_id and map_center exactly once after measuring in Nav2 map.",
        },
        sort_keys=False,
        allow_unicode=True,
    )
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(text, encoding="utf-8")


def _positive_limit(value: str) -> float:
    number = float(value)
    if not math.isfinite(number) or number <= 0.0:
        raise argparse.ArgumentTypeError("limit must be a positive finite number")
    return number


def parse_args(argv: Sequence[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pairs", type=Path, help="six measured map tunnel centers")
    parser.add_argument("--tunnels", type=Path, required=True, help="six-tunnel geometry YAML")
    parser.add_argument("--output", type=Path, required=True, help="persisted calibration YAML")
    parser.add_argument("--model", choices=("similarity", "rigid"), default="similarity")
    parser.add_argument("--max-point-residual-m", type=_positive_limit, default=0.05)
    parser.add_argument("--max-loo-residual-m", type=_positive_limit, default=0.10)
    parser.add_argument(
        "--emit-template",
        action="store_true",
        help="write a pair template instead of fitting; --pairs is then unnecessary",
    )
    args = parser.parse_args(argv)
    if not args.emit_template:
        if args.pairs is None:
            parser.error("--pairs is required unless --emit-template is used")
        if args.max_point_residual_m is None or args.max_loo_residual_m is None:
            parser.error("both residual limits are required when fitting")
    return args


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(sys.argv[1:] if argv is None else argv)
    try:
        if args.emit_template:
            emit_template(args.tunnels, args.output)
            print(f"wrote template: {args.output}")
            return 0
        tunnels = load_decision_tunnels(args.tunnels)
        pairs = load_pairs(args.pairs, tunnels)
        transform = fit_similarity(pairs, model=args.model)
        document = build_document(
            pairs,
            transform,
            model=args.model,
            max_point_residual_m=args.max_point_residual_m,
            max_loo_residual_m=args.max_loo_residual_m,
        )
        fit = document["fit"]
        if fit["approved"]:
            _atomic_write(args.output, document)
        print(json.dumps(fit, ensure_ascii=False, sort_keys=True))
        return 0 if fit["approved"] else 2
    except CalibrationError as exc:
        print(f"calibration error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
