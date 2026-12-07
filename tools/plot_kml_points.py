#!/usr/bin/env python3
"""Plot KML Point placemarks in a local east/north reference frame."""

from __future__ import annotations

import argparse
import math
import xml.etree.ElementTree as ET
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


KML_NS = {"kml": "http://www.opengis.net/kml/2.2"}
EARTH_RADIUS_M = 6_378_137.0
FONT_PATH = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"


def read_points(path: Path) -> list[tuple[float, float]]:
    root = ET.parse(path).getroot()
    points: list[tuple[float, float]] = []
    for placemark in root.findall(".//kml:Placemark", KML_NS):
        coordinates = placemark.findtext(
            "kml:Point/kml:coordinates", default="", namespaces=KML_NS
        ).strip()
        if not coordinates:
            continue
        fields = coordinates.split(",")
        if len(fields) < 2:
            raise ValueError(f"invalid Point coordinates: {coordinates!r}")
        lon, lat = float(fields[0]), float(fields[1])
        if not (math.isfinite(lon) and math.isfinite(lat)):
            raise ValueError(f"nonfinite Point coordinates: {coordinates!r}")
        points.append((lon, lat))
    if not points:
        raise ValueError(f"no KML Point placemarks found in {path}")
    return points


def font(size: int) -> ImageFont.FreeTypeFont:
    return ImageFont.truetype(FONT_PATH, size)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="source KML file")
    parser.add_argument("output", type=Path, help="output PNG file")
    args = parser.parse_args()

    geographic = read_points(args.input)
    lon0 = min(lon for lon, _ in geographic)
    lat0 = min(lat for _, lat in geographic)
    degrees_to_m = math.pi * EARTH_RADIUS_M / 180.0
    points = [
        ((lon - lon0) * degrees_to_m * math.cos(math.radians(lat0)),
         (lat - lat0) * degrees_to_m)
        for lon, lat in geographic
    ]
    max_east = max(east for east, _ in points)
    max_north = max(north for _, north in points)

    width, height = 1680, 1080
    background = (249, 251, 253, 255)
    foreground = (31, 43, 57, 255)
    secondary = (90, 105, 120, 255)
    grid = (218, 225, 231, 255)
    axis = (118, 132, 145, 255)
    marker = (17, 105, 157, 145)
    image = Image.new("RGBA", (width, height), background)
    draw = ImageDraw.Draw(image)

    # Use the same pixels-per-metre scale on both axes: field geometry is not distorted.
    left, top, right, bottom = 184, 187, 1506, 884
    x_min, y_min = -2.0, -2.0
    x_max, y_max = math.ceil(max_east / 10.0) * 10.0 + 2.0, math.ceil(max_north / 10.0) * 10.0 + 2.0
    scale = min((right - left) / (x_max - x_min), (bottom - top) / (y_max - y_min))
    plot_width = (x_max - x_min) * scale
    plot_height = (y_max - y_min) * scale
    x_offset = left + ((right - left) - plot_width) / 2
    y_offset = top + ((bottom - top) - plot_height) / 2

    def pixel(east: float, north: float) -> tuple[float, float]:
        return (x_offset + (east - x_min) * scale,
                y_offset + plot_height - (north - y_min) * scale)

    title_font = font(38)
    label_font = font(26)
    tick_font = font(21)
    note_font = font(21)
    draw.text((left, 65), "Mission 02 · KML 靶点坐标分布", font=title_font, fill=foreground)
    count_text = f"{len(points):,} 个靶点"
    count_width = draw.textbbox((0, 0), count_text, font=label_font)[2]
    draw.text((right - count_width, 82), count_text, font=label_font, fill=secondary)

    x_ticks = range(0, math.floor(x_max / 10.0) * 10 + 1, 10)
    y_ticks = range(0, math.floor(y_max / 10.0) * 10 + 1, 10)
    for value in x_ticks:
        x, _ = pixel(value, 0)
        if x < x_offset or x > x_offset + plot_width:
            continue
        draw.line((x, y_offset, x, y_offset + plot_height), fill=grid, width=2)
        text = str(value)
        text_width = draw.textbbox((0, 0), text, font=tick_font)[2]
        draw.text((x - text_width / 2, y_offset + plot_height + 13), text,
                  font=tick_font, fill=secondary)
    for value in y_ticks:
        _, y = pixel(0, value)
        if y < y_offset or y > y_offset + plot_height:
            continue
        draw.line((x_offset, y, x_offset + plot_width, y), fill=grid, width=2)
        text = str(value)
        text_width = draw.textbbox((0, 0), text, font=tick_font)[2]
        draw.text((x_offset - text_width - 16, y - 15), text,
                  font=tick_font, fill=secondary)

    dot_layer = Image.new("RGBA", image.size, (0, 0, 0, 0))
    dots = ImageDraw.Draw(dot_layer, "RGBA")
    radius = 2.3
    for east, north in points:
        x, y = pixel(east, north)
        dots.ellipse((x - radius, y - radius, x + radius, y + radius), fill=marker)
    image = Image.alpha_composite(image, dot_layer)
    draw = ImageDraw.Draw(image)
    draw.rectangle((x_offset, y_offset, x_offset + plot_width,
                    y_offset + plot_height), outline=axis, width=2)

    # The plot reference corner is constructed from two independent extrema;
    # show it explicitly so it cannot be mistaken for a KML target.
    origin_x, origin_y = pixel(0.0, 0.0)
    origin_color = (188, 78, 37, 255)
    cross_radius = 8
    draw.line((origin_x - cross_radius, origin_y - cross_radius,
               origin_x + cross_radius, origin_y + cross_radius),
              fill=origin_color, width=4)
    draw.line((origin_x - cross_radius, origin_y + cross_radius,
               origin_x + cross_radius, origin_y - cross_radius),
              fill=origin_color, width=4)
    draw.text((origin_x + 18, origin_y - 37), "(0,0) 绘图参考点",
              font=note_font, fill=origin_color)

    x_label = "东向距离 East (m)"
    x_label_width = draw.textbbox((0, 0), x_label, font=label_font)[2]
    draw.text(((width - x_label_width) / 2, 943), x_label,
              font=label_font, fill=foreground)
    y_label = "北向距离 North (m)"
    rotated = Image.new("RGBA", (400, 52), (0, 0, 0, 0))
    ImageDraw.Draw(rotated).text((0, 0), y_label, font=label_font, fill=foreground)
    rotated = rotated.rotate(90, expand=True)
    image.alpha_composite(rotated, (30, int((height - rotated.height) / 2)))
    draw = ImageDraw.Draw(image)
    origin_note = (
        f"绘图原点：KML 西南包围盒角点  ({lon0:.8f}° E, {lat0:.8f}° N)；"
        "不是 PX4 起飞原点"
    )
    draw.text((left, 1020), origin_note, font=note_font, fill=secondary)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    image.convert("RGB").save(args.output, "PNG", optimize=True)
    print(f"points={len(points)} east_extent_m={max_east:.3f} north_extent_m={max_north:.3f}")
    print(f"plot_origin_lon={lon0:.10f} plot_origin_lat={lat0:.10f}")
    print(args.output.resolve())


if __name__ == "__main__":
    main()
