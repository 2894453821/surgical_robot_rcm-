"""Viewer-only formatting of acknowledged ADS commands (no hardware imports)."""


def line_ads_text(sample, now):
    if sample is None:
        return "LINE ADS", "Waiting for successful write"
    age_ms = max(0., (now - sample["sent_monotonic_s"]) * 1000)
    status = "STALE" if age_ms > 500 else "OK"
    labels = "LINE ADS\nWrite sequence\nADS raw value\nPLC target (mm)\nModel line (mm)\nK_line\nAge (ms)"
    values = (f"{status} - command, not feedback\n{sample['sequence']}\n"
              f"{sample['raw_value']:.8f}\n{sample['plc_target_mm']:.3f}\n"
              f"{sample['model_line_mm']:.3f}\n{sample['k_line']:.6g}\n{age_ms:.0f}")
    return labels, values
