"""规则尺寸 + 容差 + 边界完整性 → 天块/地块判定。"""
from __future__ import annotations

from dataclasses import dataclass, field

SKY = "sky"
EARTH = "earth"
UNKNOWN = "unknown"

LABEL_TEXT = {SKY: "SKY 20cm", EARTH: "EARTH 35cm", UNKNOWN: "UNKNOWN"}


@dataclass
class Decision:
    label: str
    confidence: float
    target_edge: float
    interval: tuple[float, float]
    reasons: list[str] = field(default_factory=list)

    @property
    def is_sky(self) -> bool:
        return self.label == SKY

    @property
    def text(self) -> str:
        return LABEL_TEXT.get(self.label, self.label)


def decide(edge_est: float, edge_std: float, boundary_complete: bool,
           dual_color: bool, cfg) -> Decision:
    """尺寸点估计定类，不确定度区间负责"能否排除另一种解释"。"""
    k = float(cfg.sigma_multiplier)
    tol = float(cfg.tolerance_m)
    sky_d = float(cfg.sky_edge_m)
    earth_d = float(cfg.earth_edge_m)

    lo, hi = edge_est - k * edge_std, edge_est + k * edge_std
    sky_lo, sky_hi = sky_d - tol, sky_d + tol
    earth_lo, earth_hi = earth_d - tol, earth_d + tol

    in_sky = abs(edge_est - sky_d) <= tol
    in_earth = abs(edge_est - earth_d) <= tol
    rule_out_earth = hi < earth_lo
    rule_out_sky = lo > sky_hi

    reasons = [f"实测边长 {edge_est * 100:.1f}cm (σ={edge_std * 100:.1f}cm)"]
    label, confidence, target = UNKNOWN, 0.0, sky_d

    def _conf(target_edge: float) -> float:
        margin = 1.0 - abs(edge_est - target_edge) / max(tol, 1e-6)
        sigma_pen = min(1.0, edge_std / max(tol, 1e-6))
        return 0.55 + 0.40 * max(0.0, margin) * (1.0 - sigma_pen)

    if in_sky and rule_out_earth:
        label, target = SKY, sky_d
        confidence = _conf(sky_d)
        reasons.append(
            f"落在 20cm±{tol * 100:.0f}cm 容差带内；上界 {hi * 100:.1f}cm < "
            f"地块下界 {earth_lo * 100:.1f}cm，可排除地块解释")
    elif in_earth and rule_out_sky:
        label, target = EARTH, earth_d
        confidence = _conf(earth_d)
        reasons.append(
            f"落在 35cm±{tol * 100:.0f}cm 容差带内；下界 {lo * 100:.1f}cm > "
            f"天块上界 {sky_hi * 100:.1f}cm，可排除天块解释")
    elif in_sky:
        reasons.append("尺寸符合 20cm，但测量不确定度不足以排除 35cm 地块解释")
    elif in_earth:
        reasons.append("尺寸符合 35cm，但测量不确定度不足以排除 20cm 天块解释")
    elif hi < sky_lo:
        reasons.append(f"尺寸 {edge_est * 100:.1f}cm 偏小，疑似遮挡或画面截断导致测量不足")
    elif lo > earth_hi:
        reasons.append(f"尺寸 {edge_est * 100:.1f}cm 偏大，不符合任何规则物块")
    else:
        reasons.append("测量值落在 20cm 与 35cm 之间，无法唯一判定")

    if dual_color:
        if label == SKY:
            confidence = min(1.0, confidence + float(cfg.dual_color_bonus))
            reasons.append("红蓝双色拼块，与天块外观一致")
        elif label == UNKNOWN:
            reasons.append("红蓝双色，但尺寸证据不足")
    elif label == SKY:
        reasons.append("单色外观（天块通常为红蓝双拼，需复核）")
        if bool(cfg.require_dual_color):
            label = UNKNOWN
            confidence *= 0.5
            reasons.append("配置要求双色外观，单色不足以判定为天块")

    if label == SKY and not boundary_complete:
        label = UNKNOWN
        confidence *= 0.5
        reasons.append("边界不完整，20cm 的测量可能来自被遮挡的 35cm 地块")

    if label == EARTH and not boundary_complete:
        label = UNKNOWN
        confidence = 0.0
        reasons.append("边界不完整，不能确认地块的真实边长")

    return Decision(label=label, confidence=float(min(1.0, max(0.0, confidence))),
                    target_edge=float(target), interval=(float(lo), float(hi)),
                    reasons=reasons)


def is_dual_color(composition: dict[str, float], min_ratio: float) -> bool:
    return composition.get("red", 0.0) >= min_ratio and composition.get("blue", 0.0) >= min_ratio
