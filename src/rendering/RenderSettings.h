#pragma once
#include <QColor>
#include <QString>

namespace gt::rendering {
enum class RenderMode { Wireframe, Engineering, Realistic, Presentation };

// Visual settings are independent of analysis, collision meshes and design variables.
struct RenderSettings {
    RenderMode mode = RenderMode::Engineering;
    bool shadows = true;
    bool ambientOcclusion = true;
    bool ground = true;
    bool grid = true;
    bool gradient = true;
    bool depthOfField = false;
    bool transparentBackground = false;  // temporary for PNG output, no floor
    bool highQuality = false;            // temporary for offline rendering
    int shadowSize = 2048;               // 1024, 2048, 4096
    double sunAzimuth = -99.;           // degrees from +X toward +Y
    double sunElevation = 52.;           // degrees
    double sunIntensity = 1.;            // 0..3
    double environmentIntensity = 1.;    // 0..3
    double exposure = 0.;                // EV -3..+3
    double shadowStrength = .59;         // 0..1
    double occlusionStrength = .7;        // 0..1
    double focus = 0.;                   // depth relative to view center, in view widths (-1..1), positive toward viewer
    double blur = 4.;                    // maximum radius in pixels, 0..12
    double minDiameter = 3.4;            // display width in pixels, 0 disables enlargement
    double edgeRadius = 0.006;           // fraction of smallest side for box bevels 0..0.08
    QColor background = QColor(15,25,39);
    QColor floorColor = QColor(38,55,72);
    QString environmentFile;             // optional equirectangular Radiance .hdr
    bool operator==(const RenderSettings&) const = default;
    bool studio() const { return mode == RenderMode::Realistic || mode == RenderMode::Presentation; }
};
} // namespace gt::rendering
