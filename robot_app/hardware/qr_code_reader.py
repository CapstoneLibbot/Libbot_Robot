from __future__ import annotations

from typing import Any

from hardware.shelf_vision import analyze_shelf_frame


def decode_qr_codes(frame: Any, encoding: str = "utf-8") -> list[dict[str, Any]]:
    """Decode all QR codes in a frame using red-bar tier detection and book-crop enhancement."""
    analysis = analyze_shelf_frame(frame, encoding=encoding)
    book_by_qr = {
        (str(b["qr_code"]).casefold(), int(b["level_number"])): b
        for b in analysis["books"]
        if b.get("qr_code")
    }
    output: list[dict[str, Any]] = []
    for item in analysis["qr_items"]:
        matched_book = book_by_qr.get((item["qr_code"].casefold(), int(item["level_number"])))
        output.append({
            "qr_code": item["qr_code"],
            "level_number": item["level_number"],
            "center_x": item["center_x"],
            "center_y": item["center_y"],
            "is_tilted": bool(matched_book["is_tilted"]) if matched_book else False,
            "tilt_angle_deg": float(matched_book["tilt_angle_deg"]) if matched_book else 0.0,
            "bbox": matched_book["bbox"] if matched_book else item.get("rect"),
        })
    return output
