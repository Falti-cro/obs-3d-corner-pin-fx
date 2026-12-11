#include "pinfx-preview-overlay.hpp"

#include <obs-module.h>
#include <obs.h>
#include <obs-frontend-api.h>
#include <qt-display.hpp>
#include <graphics/matrix4.h>
#include <graphics/vec3.h>
#include <obs-source.h>
#include <obs.hpp>

#include <QApplication>
#include <QCursor>
#include <QMouseEvent>
#include <QKeyEvent>
#include <QPushButton>
#include <QCheckBox>
#include <QLabel>
#include <QFont>
#include <QGroupBox>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QFormLayout>
#include <QStyle>
#include <QSizePolicy>
#include <QPlatformSurfaceEvent>
#include <QWindow>
#include <QListWidget>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <mutex>

extern void pinfx_invalidate_queued_overlay_updates();

Q_DECLARE_METATYPE(OBSSource)

namespace {
constexpr int kPollIntervalMs = 150;
constexpr const char *kFilterId = "3d_pinfx_filter";
constexpr const char *kFilterName = "3D Corner Pin FX";
constexpr double kPreviewFrameThickness = 2.0;

struct Corner { double x, y; };
using Corners = std::array<Corner, 4>;

Corners readCorners(obs_source_t *filter)
{
    Corners c{{{0,0},{1,0},{1,1},{0,1}}};
    if (!filter)
        return c;

    obs_data_t *s = obs_source_get_settings(filter);
    const char *keys[4][2] = {
        {"corner_tl_x","corner_tl_y"}, {"corner_tr_x","corner_tr_y"},
        {"corner_br_x","corner_br_y"}, {"corner_bl_x","corner_bl_y"}
    };
    for (int i = 0; i < 4; ++i) {
        c[i].x = obs_data_get_double(s, keys[i][0]);
        c[i].y = obs_data_get_double(s, keys[i][1]);
    }
    obs_data_release(s);
    return c;
}

void writeCorners(obs_source_t *filter, const Corners &c)
{
    if (!filter)
        return;

    obs_data_t *s = obs_source_get_settings(filter);
    const char *keys[4][2] = {
        {"corner_tl_x","corner_tl_y"}, {"corner_tr_x","corner_tr_y"},
        {"corner_br_x","corner_br_y"}, {"corner_bl_x","corner_bl_y"}
    };
    for (int i = 0; i < 4; ++i) {
        obs_data_set_double(s, keys[i][0], c[i].x);
        obs_data_set_double(s, keys[i][1], c[i].y);
    }
    obs_source_update(filter, s);
    obs_data_release(s);
}


double cross(const Corner &a, const Corner &b, const Corner &c)
{
    return (b.x-a.x)*(c.y-b.y) - (b.y-a.y)*(c.x-b.x);
}

// A valid pin remains a convex quad with its original winding. The small
// positive margin permits an almost-collapsed triangle, but never a flip.
bool isValidQuad(const Corners &q)
{
    constexpr double minCross = 1.0e-5;
    double signedArea = 0.0;
    for (int i=0;i<4;++i) {
        const Corner &a=q[i], &b=q[(i+1)%4], &c=q[(i+2)%4];
        const double turn=cross(a,b,c);
        if (!std::isfinite(turn) || turn <= minCross)
            return false;
        signedArea += a.x*b.y-b.x*a.y;
    }
    return std::isfinite(signedArea) && signedArea > minCross*4.0;
}

double distanceOutside(double value, double minimum, double maximum)
{
    if (value < minimum)
        return minimum - value;
    if (value > maximum)
        return value - maximum;
    return 0.0;
}

bool coordinateWithinOrMovingInward(double from, double to,
                                     double minimum, double maximum)
{
    // When the current point is inside the source bounds, the candidate must
    // remain inside. If it is already outside, permit any movement that
    // reduces its distance to the bounds. Do not require each coordinate to
    // move monotonically: a valid diagonal/perspective edge drag can move one
    // coordinate slightly outward while moving the point inward overall.
    const double fromOutside = distanceOutside(from, minimum, maximum);
    const double toOutside = distanceOutside(to, minimum, maximum);
    if (fromOutside <= 1.0e-9)
        return toOutside <= 1.0e-9;
    return toOutside < fromOutside;
}

bool pointWithinOrMovingInward(const Corner &from, const Corner &to,
                               double marginX, double marginY)
{
    return coordinateWithinOrMovingInward(from.x, to.x, marginX, 1.0-marginX) &&
           coordinateWithinOrMovingInward(from.y, to.y, marginY, 1.0-marginY);
}

Corners constrainCornerMove(const Corners &from, const Corners &candidate,
                            double marginX, double marginY)
{
    // Every visible corner must stay inside the source bounds, regardless
    // of which handle is dragged or whether Shift is held. If a corner is
    // already outside due to an older state, only movement back inward is
    // accepted until it re-enters the canvas.
    auto acceptable = [&](const Corners &q) {
        if (!isValidQuad(q))
            return false;
        for (int i = 0; i < 4; ++i) {
            if (!pointWithinOrMovingInward(from[i], q[i], marginX, marginY))
                return false;
        }
        return true;
    };
    if (acceptable(candidate))
        return candidate;

    double low=0.0, high=1.0;
    Corners best=from;
    for (int iteration=0; iteration<28; ++iteration) {
        const double t=(low+high)*0.5;
        Corners test=from;
        for (int i = 0; i < 4; ++i) {
            test[i].x=from[i].x+(candidate[i].x-from[i].x)*t;
            test[i].y=from[i].y+(candidate[i].y-from[i].y)*t;
        }
        if (acceptable(test)) {
            low=t;
            best=test;
        } else {
            high=t;
        }
    }
    return best;
}

Corners constrainEdgeMove(const Corners &from, const Corners &candidate,
                          int edge, double marginX, double marginY)
{
    // Both endpoints of the moved edge and the two untouched corners are
    // checked in both axes. Shift changes the movement direction only; it
    // never disables the source-canvas boundary.
    auto acceptable = [&](const Corners &q) {
        if (!isValidQuad(q))
            return false;
        for (int i = 0; i < 4; ++i) {
            if (!pointWithinOrMovingInward(from[i], q[i], marginX, marginY))
                return false;
        }
        return true;
    };
    if (acceptable(candidate))
        return candidate;

    double low=0.0, high=1.0;
    Corners best=from;
    for (int iteration=0; iteration<28; ++iteration) {
        const double t=(low+high)*0.5;
        Corners test=from;
        for (int i = 0; i < 4; ++i) {
            test[i].x=from[i].x+(candidate[i].x-from[i].x)*t;
            test[i].y=from[i].y+(candidate[i].y-from[i].y)*t;
        }
        if (acceptable(test)) {
            low=t;
            best=test;
        } else {
            high=t;
        }
    }
    return best;
}

struct Rect { double x, y, w, h; };

struct Point { double x, y; };

bool solveHomographyFromPoints(const Point src[4], const Point dst[4], double h[8])
{
    double a[8][9]{};
    for (int i=0;i<4;++i) {
        const double u=src[i].x, v=src[i].y, x=dst[i].x, y=dst[i].y;
        const int r=i*2;
        a[r][0]=u; a[r][1]=v; a[r][2]=1; a[r][6]=-u*x; a[r][7]=-v*x; a[r][8]=x;
        a[r+1][3]=u; a[r+1][4]=v; a[r+1][5]=1; a[r+1][6]=-u*y; a[r+1][7]=-v*y; a[r+1][8]=y;
    }
    for (int col=0;col<8;++col) {
        int pivot=col;
        for (int row=col+1;row<8;++row)
            if (std::abs(a[row][col])>std::abs(a[pivot][col])) pivot=row;
        if (std::abs(a[pivot][col])<1e-10) return false;
        if (pivot!=col) for (int j=col;j<9;++j) std::swap(a[pivot][j],a[col][j]);
        const double div=a[col][col];
        for (int j=col;j<9;++j) a[col][j]/=div;
        for (int row=0;row<8;++row) if(row!=col) {
            const double f=a[row][col];
            for(int j=col;j<9;++j) a[row][j]-=f*a[col][j];
        }
    }
    for(int i=0;i<8;++i) h[i]=a[i][8];
    return true;
}

bool solveHomography(const Corners &q, double h[8])
{
    const Point src[4]={{0,0},{1,0},{1,1},{0,1}};
    Point dst[4];
    for(int i=0;i<4;++i) dst[i]={q[i].x,q[i].y};
    return solveHomographyFromPoints(src,dst,h);
}
Point mapPoint(const double h[8], double u, double v)
{
    const double d=h[6]*u+h[7]*v+1.0;
    return {(h[0]*u+h[1]*v+h[2])/d,(h[3]*u+h[4]*v+h[5])/d};
}

// Match the source-space rotation used by the filter capture. Rotation is
// performed in pixel coordinates so non-square sources are not distorted.
Point rotateSourcePoint(double u, double v, double angleDegrees,
                        double zoom, uint32_t sourceW, uint32_t sourceH)
{
    constexpr double pi = 3.14159265358979323846;
    const double angle = angleDegrees * pi / 180.0;
    const double cs = std::cos(angle);
    const double sn = std::sin(angle);
    const double rotatedWidth = zoom *
        (std::abs(cs) * sourceW + std::abs(sn) * sourceH);
    const double rotatedHeight = zoom *
        (std::abs(sn) * sourceW + std::abs(cs) * sourceH);
    const double fit = std::min({1.0,
        (double)sourceW / std::max(rotatedWidth, 1.0),
        (double)sourceH / std::max(rotatedHeight, 1.0)});
    const double x = (u - 0.5) * (double)sourceW;
    const double y = (v - 0.5) * (double)sourceH;
    return {0.5 + (cs*x - sn*y) * fit / (double)sourceW,
            0.5 + (sn*x + cs*y) * fit / (double)sourceH};
}

Rect fittedImageRect(uint32_t sourceW, uint32_t sourceH,
                     uint32_t displayW, uint32_t displayH)
{
    const double sw = std::max(1u, sourceW);
    const double sh = std::max(1u, sourceH);
    const double scale = std::min(displayW / sw, displayH / sh);
    const double w = sw * scale;
    const double h = sh * scale;
    return {(displayW - w) * 0.5, (displayH - h) * 0.5, w, h};
}

Rect insetImageRect(const Rect &canvas, double inset)
{
    const double dx = std::min(inset, canvas.w * 0.5);
    const double dy = std::min(inset, canvas.h * 0.5);
    return {canvas.x + dx, canvas.y + dy,
            std::max(0.0, canvas.w - 2.0 * dx),
            std::max(0.0, canvas.h - 2.0 * dy)};
}

struct Vec2 { double x, y; };

void vertex(double x, double y)
{
    gs_vertex2f((float)x, (float)y);
}

void triangle(const Vec2 &a, const Vec2 &b, const Vec2 &c)
{
    vertex(a.x, a.y);
    vertex(b.x, b.y);
    vertex(c.x, c.y);
}

// Emit a constant-alpha strip on one side of a line. Each alpha band is
// rendered in its own Solid pass, so no per-vertex color array is needed.
bool pointInQuad(const Vec2 &p, const Vec2 q[4])
{
    bool inside = false;
    for (int i = 0, j = 3; i < 4; j = i++) {
        const bool crosses = ((q[i].y > p.y) != (q[j].y > p.y)) &&
            (p.x < (q[j].x - q[i].x) * (p.y - q[i].y) /
                       (q[j].y - q[i].y) + q[i].x);
        if (crosses)
            inside = !inside;
    }
    return inside;
}



void circle(const Vec2 &center, double radius)
{
    constexpr int segments = 20;
    constexpr double pi = 3.14159265358979323846;
    for (int i = 0; i < segments; ++i) {
        const double a0 = (2.0 * pi * i) / segments;
        const double a1 = (2.0 * pi * (i + 1)) / segments;
        const Vec2 p0{center.x + std::cos(a0) * radius,
                      center.y + std::sin(a0) * radius};
        const Vec2 p1{center.x + std::cos(a1) * radius,
                      center.y + std::sin(a1) * radius};
        triangle(center, p0, p1);
    }
}

void square(const Vec2 &center, double halfSize)
{
    const Vec2 tl{center.x-halfSize, center.y-halfSize};
    const Vec2 tr{center.x+halfSize, center.y-halfSize};
    const Vec2 br{center.x+halfSize, center.y+halfSize};
    const Vec2 bl{center.x-halfSize, center.y+halfSize};
    triangle(tl,tr,br);
    triangle(tl,br,bl);
}

void filledRect(double x, double y, double width, double height)
{
    const Vec2 tl{x, y};
    const Vec2 tr{x + width, y};
    const Vec2 br{x + width, y + height};
    const Vec2 bl{x, y + height};
    triangle(tl, tr, br);
    triangle(tl, br, bl);
}

void rectOutline(double x, double y, double width, double height, double thickness)
{
    if (width <= 0.0 || height <= 0.0 || thickness <= 0.0)
        return;

    // Snap every edge inward to the pixel grid. The outline therefore
    // stays completely inside the fitted canvas even when that canvas
    // touches the OBS display's clipping boundary.
    const double left = std::ceil(x);
    const double top = std::ceil(y);
    const double right = std::floor(x + width);
    const double bottom = std::floor(y + height);
    const double t = std::max(1.0, std::floor(thickness + 0.5));
    const double w = right - left;
    const double h = bottom - top;
    if (w <= 0.0 || h <= 0.0)
        return;

    const double horizontalT = std::min(t, h);
    const double verticalT = std::min(t, w);
    const double middleH = std::max(0.0, h - 2.0 * horizontalT);

    // Four non-overlapping, integer-aligned strips. All three pixels of
    // every edge are drawn inward; none depend on pixels outside the clip.
    filledRect(left, top, w, horizontalT);
    filledRect(left, bottom - horizontalT, w, horizontalT);
    filledRect(left, top + horizontalT, verticalT, middleH);
    filledRect(right - verticalT, top + horizontalT, verticalT, middleH);
}



template<typename Draw>
void drawSolid(gs_effect_t *effect, gs_eparam_t *colorParam,
               const struct vec4 &color, Draw draw)
{
    gs_effect_set_vec4(colorParam, &color);
    while (gs_effect_loop(effect, "Solid")) {
        gs_render_start(true);
        draw();
        gs_render_stop(GS_TRIS);
    }
}
}

PinFXPreviewOverlay::PinFXPreviewOverlay(QObject *parent)
    : QObject(parent)
{
    scanTimer.setInterval(kPollIntervalMs);
    connect(&scanTimer, &QTimer::timeout, this, [this] { tick(); });

    // Poll modifiers while hovering a handle. OBS or another focused
    // widget may consume Qt key events, so update the cursor independently.
    shiftCursorTimer.setInterval(16);
    connect(&shiftCursorTimer, &QTimer::timeout, this, [this] {
        if (!displayWidget ||
            (!hoveringEdge && !hoveringCorner) ||
            draggingCorner >= 0 || draggingWhole) {
            return;
        }
        const Qt::KeyboardModifiers modifiers =
            QApplication::queryKeyboardModifiers();
        const bool shiftDown = (modifiers & Qt::ShiftModifier) != 0;
        const bool altDown = (modifiers & Qt::AltModifier) != 0;

        if (hoveringCorner) {
            if (shiftDown && altDown) {
                displayWidget->setCursor(Qt::CrossCursor);
            } else if (shiftDown) {
                displayWidget->setCursor(Qt::SizeHorCursor);
            } else if (altDown) {
                displayWidget->setCursor(Qt::SizeVerCursor);
            } else {
                displayWidget->setCursor(Qt::CrossCursor);
            }
            return;
        }

        if (shiftDown != shiftCursorShiftDown) {
            shiftCursorShiftDown = shiftDown;
            displayWidget->setCursor(
                shiftDown ? edgeShiftCursor : edgeNormalCursor);
        }
    });
}

PinFXPreviewOverlay::~PinFXPreviewOverlay()
{
    scanTimer.stop();
    shiftCursorTimer.stop();
    obs_frontend_remove_event_callback(frontendEvent, this);
    detachDrawCallback();


    
    if (displayWidget)
        displayWidget->removeEventFilter(this);
    if (displayWindow)
        displayWindow->removeEventFilter(this);

    std::lock_guard<std::mutex> lock(stateMutex);
    if (filterSource)
        obs_weak_source_release(filterSource);
    if (targetSource)
        obs_weak_source_release(targetSource);
    filterSource = nullptr;
    targetSource = nullptr;
}

void PinFXPreviewOverlay::start()
{
    obs_frontend_add_event_callback(frontendEvent, this);
    tick();
    scanTimer.start();
}

void PinFXPreviewOverlay::frontendEvent(enum obs_frontend_event event, void *data)
{
    auto *self = static_cast<PinFXPreviewOverlay *>(data);
    if (event == OBS_FRONTEND_EVENT_SCENE_COLLECTION_CLEANUP || event == OBS_FRONTEND_EVENT_EXIT) {
        pinfx_invalidate_queued_overlay_updates();
        self->resetForSceneCollection();
        if (event == OBS_FRONTEND_EVENT_EXIT)
            self->scanTimer.stop();
    }
}

void PinFXPreviewOverlay::resetForSceneCollection()
{
    detachDrawCallback();
    
    if (displayWidget) displayWidget->removeEventFilter(this);
    if (displayWindow) displayWindow->removeEventFilter(this);
    displayWidget = nullptr;
    displayWindow = nullptr;
    filtersWindow = nullptr;
    std::lock_guard<std::mutex> lock(stateMutex);
    if (filterSource) obs_weak_source_release(filterSource);
    if (targetSource) obs_weak_source_release(targetSource);
    filterSource = nullptr;
    targetSource = nullptr;
    editMode = false;
    draggingCorner = draggingEdge = -1;
    draggingWhole = false;
}

void PinFXPreviewOverlay::setEditTarget(obs_source *source, bool enabled)
{
    bool changed = false;
    {
        std::lock_guard<std::mutex> lock(stateMutex);
        const bool sameTarget = source && targetSource &&
            obs_weak_source_references_source(targetSource, source);
        if (!sameTarget) {
            if (targetSource) obs_weak_source_release(targetSource);
            targetSource = source ? obs_source_get_weak_source(source) : nullptr;
            if (filterSource) obs_weak_source_release(filterSource);
            filterSource = nullptr;
            changed = true;
        }
        editMode = enabled;
    }

    if (changed || !enabled)
        detachDrawCallback();
    tick();
}

void PinFXPreviewOverlay::clearEditTarget(obs_source *source)
{
    bool matches = false;
    {
        std::lock_guard<std::mutex> lock(stateMutex);
        matches = targetSource && source && obs_weak_source_references_source(targetSource, source);
    }
    if (matches)
        setEditTarget(nullptr, false);
}

void PinFXPreviewOverlay::detachDrawCallback()
{
    obs_display_t *oldDisplay = nullptr;
    {
        std::lock_guard<std::mutex> lock(stateMutex);
        oldDisplay = displayHandle;
        displayHandle = nullptr;
    }
    if (oldDisplay) {
        // Restore the OBS preview widget's original theme background while
        // the same native display is still alive.
        if (hasOriginalDisplayBackgroundColor && displayWidget) {
            auto *widget = static_cast<OBSQTDisplay *>(displayWidget.data());
            if (widget->GetDisplay() == oldDisplay)
                obs_display_set_background_color(oldDisplay, originalDisplayBackgroundColor);
        }
        obs_display_remove_draw_callback(oldDisplay, drawPreview, this);
    }
    hasOriginalDisplayBackgroundColor = false;
}


bool PinFXPreviewOverlay::applyFilterWindowLayout(QWidget *window)
{
    if (!window)
        return false;

        // OBS places OBS_TEXT_INFO in the right-hand field column by default.
        // Make the Shift hint span the full properties row so its left edge
        // aligns with the other controls.
        QWidget *propertiesContainer =
            window->findChild<QWidget *>(QStringLiteral("PropertiesContainer"));
        auto *propertiesForm = propertiesContainer
            ? qobject_cast<QFormLayout *>(propertiesContainer->layout()) : nullptr;
        if (!propertiesForm)
            return false;

        bool hintFound = false;
        for (QLabel *label : window->findChildren<QLabel *>()) {
            if (label->text().startsWith(QStringLiteral(
                    "Hold SHIFT to move sides parallel."))) {
                hintFound = true;
                break;
            }
        }
        bool guidesCheckFound = false;
        for (QCheckBox *check : window->findChildren<QCheckBox *>()) {
            if (check->text() == QStringLiteral(
                    "Show perspective guides inside image")) {
                guidesCheckFound = true;
                break;
            }
        }
        QGroupBox *transformGroup = nullptr;
        for (QGroupBox *group : window->findChildren<QGroupBox *>()) {
            if (group->title() == QStringLiteral("Standard Transformations")) {
                transformGroup = group;
                break;
            }
        }
        if (!hintFound || !guidesCheckFound || !transformGroup ||
            window->findChildren<QDoubleSpinBox *>().size() < 2)
            return false;

        for (QLabel *label : window->findChildren<QLabel *>()) {
            if (label->text().startsWith(QStringLiteral(
                    "Hold SHIFT to move sides parallel."))) {
                label->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
                label->setWordWrap(true);
                label->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
                // tick() runs repeatedly; reduce the inherited OBS font only once.
                if (!label->property("pinfxHintFontAdjusted").toBool()) {
                    QFont hintFont = label->font();
                    hintFont.setPointSize(std::max(1, hintFont.pointSize() - 1));
                    label->setFont(hintFont);
                    label->setProperty("pinfxHintFontAdjusted", true);
                }
                if (propertiesForm) {
                    int row = -1;
                    QFormLayout::ItemRole role;
                    const int index = propertiesForm->indexOf(label);
                    if (index >= 0) {
                        propertiesForm->getItemPosition(index, &row, &role);
                        QLayoutItem *oldItem = propertiesForm->takeAt(index);
                        delete oldItem;
                        if (row >= 0)
                            propertiesForm->setWidget(
                                row, QFormLayout::SpanningRole, label);
                    }
                }
            }

            const QString text = label->text();
            if (text == QStringLiteral("Zoom") ||
                text == QStringLiteral("Rotation")) {
                label->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
                label->setFixedWidth(72);
            }
        }

        // Put the perspective-guides checkbox in a spanning row so its
        // caption starts at the same left edge as the other property controls.
        for (QCheckBox *check : window->findChildren<QCheckBox *>()) {
            if (check->text() != QStringLiteral("Show perspective guides inside image"))
                continue;
            check->setLayoutDirection(Qt::LeftToRight);
            if (!propertiesForm)
                continue;
            const int index = propertiesForm->indexOf(check);
            if (index < 0)
                continue;
            int row = -1;
            QFormLayout::ItemRole role;
            propertiesForm->getItemPosition(index, &row, &role);
            QLayoutItem *oldItem = propertiesForm->takeAt(index);
            delete oldItem;
            if (row >= 0) {
                propertiesForm->setWidget(row, QFormLayout::SpanningRole, check);
                check->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
                propertiesForm->setAlignment(
                    check, Qt::AlignLeft | Qt::AlignVCenter);
            }
        }

        // Identical spin-box widths make the Zoom and Rotation sliders end
        // at the same x-coordinate and give both numeric controls equal width.
        for (QDoubleSpinBox *spin : window->findChildren<QDoubleSpinBox *>())
            spin->setFixedWidth(68);

        // OBS 28 builds every group with a QFormLayout and stacks button
        // properties vertically. Replace only the Transform group's layout
        // with a native QGridLayout, keeping the original OBS QPushButtons
        // (and therefore their property callbacks) intact.
        for (QGroupBox *group : window->findChildren<QGroupBox *>()) {
            if (group->title() != QStringLiteral("Standard Transformations"))
                continue;
            auto *form = qobject_cast<QFormLayout *>(group->layout());
            if (!form)
                continue;

            QPushButton *rotateCCW = nullptr;
            QPushButton *rotateCW = nullptr;
            QPushButton *flipH = nullptr;
            QPushButton *flipV = nullptr;
            for (QPushButton *button : group->findChildren<QPushButton *>()) {
                const QString text = button->text().trimmed();
                if (text == QStringLiteral("-90°")) rotateCCW = button;
                else if (text == QStringLiteral("+90°")) rotateCW = button;
                else if (text == QStringLiteral("Flip H")) flipH = button;
                else if (text == QStringLiteral("Flip V")) flipV = button;
            }
            if (!rotateCCW || !rotateCW || !flipH || !flipV)
                continue;

            if (group->property("pinfxGridLayoutInstalled").toBool())
                continue;

            const int marginsTop = form->contentsMargins().top();
            const int marginsBottom = form->contentsMargins().bottom();
            while (form->count() > 0) {
                QLayoutItem *item = form->takeAt(form->count() - 1);
                if (!item)
                    break;
                delete item;
            }
            delete form;

            auto *grid = new QGridLayout(group);
            // Match the reference layout: more breathing room on the
            // left of the grid, while keeping the right inset compact.
            grid->setContentsMargins(24, marginsTop,
                                     8, marginsBottom);
            grid->setHorizontalSpacing(8);
            grid->setVerticalSpacing(6);
            grid->setColumnStretch(0, 0);
            grid->setColumnStretch(1, 0);
            grid->setColumnMinimumWidth(0, 0);
            grid->setColumnMinimumWidth(1, 0);
            grid->setAlignment(Qt::AlignLeft);

            const auto prepareButton = [](QPushButton *button,
                                          QStyle::StandardPixmap icon) {
                button->setIcon(button->style()->standardIcon(icon));
                button->setSizePolicy(QSizePolicy::Fixed,
                                      QSizePolicy::Fixed);
                button->setMinimumWidth(0);
                button->setMaximumWidth(110);
            };
            prepareButton(rotateCCW, QStyle::SP_ArrowBack);
            prepareButton(rotateCW, QStyle::SP_ArrowForward);
            flipH->setText(QStringLiteral("↔  Flip H"));
            flipV->setText(QStringLiteral("↕  Flip V"));
            for (QPushButton *button : {flipH, flipV}) {
                button->setSizePolicy(QSizePolicy::Fixed,
                                      QSizePolicy::Fixed);
                button->setMinimumWidth(0);
                button->setMaximumWidth(110);
            }

            grid->addWidget(rotateCCW, 0, 0);
            grid->addWidget(rotateCW, 0, 1);
            grid->addWidget(flipH, 1, 0);
            grid->addWidget(flipV, 1, 1);
            group->setProperty("pinfxGridLayoutInstalled", true);
        }
    
    return true;
}

void PinFXPreviewOverlay::tick()
{
    obs_source_t *target = nullptr;
    bool enabled = false;
    {
        std::lock_guard<std::mutex> lock(stateMutex);
        enabled = editMode;
        if (targetSource)
            target = obs_weak_source_get_source(targetSource);
    }

    if (!enabled || !target) {
        detachDrawCallback();
        if (target)
            obs_source_release(target);
        return;
    }

    const QString name = QString::fromUtf8(obs_source_get_name(target));

    QWidget *window = nullptr;
    for (QWidget *w : QApplication::topLevelWidgets()) {
        if (w->isVisible() &&
            QString::fromLatin1(w->metaObject()->className()) == "OBSBasicFilters" &&
            w->windowTitle().contains(name, Qt::CaseSensitive)) {
            window = w;
            break;
        }
    }
    if (filtersWindow != window) {
        if (effectFilterList)
            effectFilterList->removeEventFilter(this);
        if (asyncFilterList)
            asyncFilterList->removeEventFilter(this);
        effectFilterList = nullptr;
        asyncFilterList = nullptr;
        activeFilterList = nullptr;
        std::lock_guard<std::mutex> lock(stateMutex);
        filterSelected = false;
    }
    filtersWindow = window;
    if (!window) {
        activeFilterList = nullptr;
        {
            std::lock_guard<std::mutex> lock(stateMutex);
            filterSelected = false;
        }
        detachDrawCallback();
        obs_source_release(target);
        return;
    }

    auto *effectList = window->findChild<QListWidget *>(
        QStringLiteral("effectFilters"));
    auto *asyncList = window->findChild<QListWidget *>(
        QStringLiteral("asyncFilters"));

    const auto trackFilterList = [this](QListWidget *list) {
        if (!list)
            return;
        list->installEventFilter(this);
        connect(list, &QListWidget::currentRowChanged, this,
                [this, list](int) {
                    activeFilterList = list;
                    tick();
                });
    };

    if (effectFilterList != effectList) {
        if (effectFilterList)
            effectFilterList->removeEventFilter(this);
        effectFilterList = effectList;
        trackFilterList(effectFilterList);
    }
    if (asyncFilterList != asyncList) {
        if (asyncFilterList)
            asyncFilterList->removeEventFilter(this);
        asyncFilterList = asyncList;
        trackFilterList(asyncFilterList);
    }

    // On first attachment, recover which list currently owns the selection.
    // Once known, keep that list active while the user edits its properties.
    if (!activeFilterList) {
        QWidget *focus = QApplication::focusWidget();
        if (effectFilterList &&
            (effectFilterList->hasFocus() ||
             (focus && effectFilterList->isAncestorOf(focus))))
            activeFilterList = effectFilterList;
        else if (asyncFilterList &&
                 (asyncFilterList->hasFocus() ||
                  (focus && asyncFilterList->isAncestorOf(focus))))
            activeFilterList = asyncFilterList;
    }

    obs_source_t *foundFilter =
        obs_source_get_filter_by_name(target, kFilterName);
    if (!foundFilter ||
        std::strcmp(obs_source_get_id(foundFilter), kFilterId) != 0) {
        if (foundFilter)
            obs_source_release(foundFilter);
        detachDrawCallback();
        obs_source_release(target);
        return;
    }

    const QListWidgetItem *activeItem =
        activeFilterList ? activeFilterList->currentItem() : nullptr;
    OBSSource selectedFilter;
    if (activeItem)
        selectedFilter = activeItem->data(Qt::UserRole).value<OBSSource>();

    const bool selected = selectedFilter && selectedFilter == foundFilter;
    bool selectionChanged = false;
    {
        std::lock_guard<std::mutex> lock(stateMutex);
        selectionChanged = filterSelected != selected;
        filterSelected = selected;
        if (selectionChanged && !selected) {
            draggingCorner = -1;
            draggingEdge = -1;
            draggingWhole = false;
        }
    }
    if (selectionChanged && !selected && displayWidget)
        displayWidget->unsetCursor();
    if (window && !window->property("pinfxLayoutSetupDone").toBool() &&
        !window->property("pinfxLayoutSetupPending").toBool()) {
        window->setProperty("pinfxLayoutSetupPending", true);
        QPointer<QWidget> windowGuard(window);
        QTimer::singleShot(50, this, [this, windowGuard] {
            if (!windowGuard)
                return;
            windowGuard->setProperty("pinfxLayoutSetupPending", false);
            if (!windowGuard->isVisible() ||
                windowGuard->property("pinfxLayoutSetupDone").toBool())
                return;
            if (applyFilterWindowLayout(windowGuard))
                windowGuard->setProperty("pinfxLayoutSetupDone", true);
        });
    }
    if (!window) {
        detachDrawCallback();
        obs_source_release(target);
        return;
    }

    bool filterChanged = false;
    {
        std::lock_guard<std::mutex> lock(stateMutex);
        if (!filterSource || !obs_weak_source_references_source(filterSource, foundFilter)) {
            if (filterSource) obs_weak_source_release(filterSource);
            filterSource = obs_source_get_weak_source(foundFilter);
            filterChanged = true;
        }
    }
    if (filterChanged)
        detachDrawCallback();

    OBSQTDisplay *display = nullptr;
    for (QWidget *w : window->findChildren<QWidget *>()) {
        if (QString::fromLatin1(w->metaObject()->className()) == "OBSQTDisplay") {
            display = static_cast<OBSQTDisplay *>(w);
            break;
        }
    }

    QWidget *newWidget = display;
    if (displayWidget != newWidget) {
        if (displayWidget)
            displayWidget->removeEventFilter(this);
        shiftCursorTimer.stop();
        hoveringEdge = false;
        if (displayWindow)
            displayWindow->removeEventFilter(this);
        detachDrawCallback();

        displayWidget = newWidget;
        displayWindow = display ? display->windowHandle() : nullptr;
        if (displayWidget) {
            displayWidget->setMouseTracking(true);
            displayWidget->setAttribute(Qt::WA_Hover, true);
            displayWidget->installEventFilter(this);
            hoveringEdge = false;
            shiftCursorTimer.start();
        }
        if (displayWindow)
            displayWindow->installEventFilter(this);
    }

    obs_display_t *newHandle = display ? display->GetDisplay() : nullptr;
    obs_display_t *currentHandle = nullptr;
    {
        std::lock_guard<std::mutex> lock(stateMutex);
        currentHandle = displayHandle;
    }

    if (currentHandle && currentHandle != newHandle)
        detachDrawCallback();

    if (newHandle) {
        bool attach = false;
        {
            std::lock_guard<std::mutex> lock(stateMutex);
            if (!displayHandle) {
                displayHandle = newHandle;
                attach = true;
            }
        }
        if (attach) {
            // Make the unused preview canvas area clearly distinguishable
            // from OBS' normal grey editor background.
            originalDisplayBackgroundColor = display->backgroundColor;
            hasOriginalDisplayBackgroundColor = true;
            obs_display_set_background_color(newHandle, 0xFF000000);

            obs_display_add_draw_callback(newHandle, drawPreview, this);
        }
    }

    obs_source_release(foundFilter);
    obs_source_release(target);
}

void PinFXPreviewOverlay::drawPreview(void *data, uint32_t cx, uint32_t cy)
{
    static_cast<PinFXPreviewOverlay *>(data)->drawHandles(cx, cy);
}

void PinFXPreviewOverlay::drawHandles(uint32_t cx, uint32_t cy)
{
    obs_source_t *filter = nullptr;
    obs_source_t *source = nullptr;
    bool enabled = false;
    bool selected = false;
    {
        std::lock_guard<std::mutex> lock(stateMutex);
        enabled = editMode;
        selected = filterSelected;
        if (filterSource)
            filter = obs_weak_source_get_source(filterSource);
        if (targetSource)
            source = obs_weak_source_get_source(targetSource);
    }
    if (!enabled || !selected || !filter || !source || !cx || !cy) {
        if (source)
            obs_source_release(source);
        if (filter)
            obs_source_release(filter);
        return;
    }

    const uint32_t sourceW = obs_source_get_base_width(source);
    const uint32_t sourceH = obs_source_get_base_height(source);
    if (!sourceW || !sourceH) {
        obs_source_release(source);
        obs_source_release(filter);
        return;
    }

    const Corners corners = readCorners(filter);
    obs_data_t *settings = obs_source_get_settings(filter);
    const double zoom = std::clamp(obs_data_get_double(settings, "zoom"), 0.1, 1.0);
    const double rotation = obs_data_get_double(settings, "rotation");
    obs_data_release(settings);
    const Rect canvas = fittedImageRect(sourceW, sourceH, cx, cy);
    const Rect r = insetImageRect(canvas, kPreviewFrameThickness);
    double homography[8];
    if (!solveHomography(corners, homography)) {
        obs_source_release(source);
        obs_source_release(filter);
        return;
    }
    const double inset = (1.0 - zoom) * 0.5;
    const Point sourceCorners[4] = {
        rotateSourcePoint(inset, inset, rotation, zoom, sourceW, sourceH),
        rotateSourcePoint(1.0-inset, inset, rotation, zoom, sourceW, sourceH),
        rotateSourcePoint(1.0-inset, 1.0-inset, rotation, zoom, sourceW, sourceH),
        rotateSourcePoint(inset, 1.0-inset, rotation, zoom, sourceW, sourceH)
    };
    const Point imageCorners[4] = {
        mapPoint(homography, sourceCorners[0].x, sourceCorners[0].y),
        mapPoint(homography, sourceCorners[1].x, sourceCorners[1].y),
        mapPoint(homography, sourceCorners[2].x, sourceCorners[2].y),
        mapPoint(homography, sourceCorners[3].x, sourceCorners[3].y)
    };
    Vec2 points[4];
    for (int i=0;i<4;++i)
        points[i] = {r.x + imageCorners[i].x*r.w,
                     r.y + imageCorners[i].y*r.h};
    gs_viewport_push();
    gs_projection_push();
    gs_matrix_push();
    gs_set_viewport(0, 0, (int)cx, (int)cy);
    gs_ortho(0.0f, (float)cx, 0.0f, (float)cy, -100.0f, 100.0f);

    gs_blend_state_push();
    gs_blend_function(GS_BLEND_SRCALPHA, GS_BLEND_INVSRCALPHA);
    gs_effect_t *solid = obs_get_base_effect(OBS_EFFECT_SOLID);
    gs_eparam_t *colorParam = solid
        ? gs_effect_get_param_by_name(solid, "color") : nullptr;
    if (!solid || !colorParam) {
    } else {
    }
    if (solid && colorParam) {
        struct vec4 color;

        // The movable image area is the source-aspect rectangle used by
        // the drag-coordinate mapping below. Keep the surrounding OBS preview
        // in its original grey and use black only inside this usable canvas.
        // OBS 28's native preview background grey (qt-display.hpp).
        // Use the actual OBS constant rather than a cached display value:
        // the display background is temporarily black while this overlay is active.
        const uint32_t bg = GREY_COLOR_BACKGROUND;
        const float bgR = (bg & 0xFF) / 255.0f;
        const float bgG = ((bg >> 8) & 0xFF) / 255.0f;
        const float bgB = ((bg >> 16) & 0xFF) / 255.0f;
        vec4_set(&color, bgR, bgG, bgB, 1.0f);
        drawSolid(solid, colorParam, color, [&] {
            // Letterbox/pillarbox areas outside the movable canvas.
            filledRect(0.0, 0.0, cx, std::max(0.0, canvas.y));
            filledRect(0.0, canvas.y + canvas.h, cx,
                       std::max(0.0, cy - (canvas.y + canvas.h)));
            filledRect(0.0, canvas.y, std::max(0.0, canvas.x), canvas.h);
            filledRect(canvas.x + canvas.w, canvas.y,
                       std::max(0.0, cx - (canvas.x + canvas.w)), canvas.h);
        });

        // Draw the 2 px red frame 1 px outside the fitted canvas on all
        // four sides. Keep the image inset and all drag/edge logic unchanged.
        vec4_set(&color, 0.92f, 0.10f, 0.10f, 1.0f);
        drawSolid(solid, colorParam, color, [&] {
            rectOutline(canvas.x - 1.0, canvas.y - 1.0,
                        canvas.w + 2.0, canvas.h + 2.0,
                        kPreviewFrameThickness);
        });

        // Handles are deliberately drawn after the connecting lines.
        vec4_set(&color, 0.08f, 0.08f, 0.08f, 1.0f);
        drawSolid(solid, colorParam, color, [&] {
            for (const Vec2 &p : points)
                circle(p, 7.5);
        });

        vec4_set(&color, 1.0f, 0.80f, 0.10f, 1.0f);
        drawSolid(solid, colorParam, color, [&] {
            for (const Vec2 &p : points)
                circle(p, 5.5);
        });

        const Vec2 edgeMidpoints[4] = {
            {(points[0].x+points[1].x)*0.5, (points[0].y+points[1].y)*0.5},
            {(points[1].x+points[2].x)*0.5, (points[1].y+points[2].y)*0.5},
            {(points[2].x+points[3].x)*0.5, (points[2].y+points[3].y)*0.5},
            {(points[3].x+points[0].x)*0.5, (points[3].y+points[0].y)*0.5}
        };
        vec4_set(&color, 0.08f, 0.08f, 0.08f, 1.0f);
        drawSolid(solid, colorParam, color, [&] {
            for (const Vec2 &p : edgeMidpoints)
                square(p, 6.5);
        });
        vec4_set(&color, 1.0f, 0.80f, 0.10f, 1.0f);
        drawSolid(solid, colorParam, color, [&] {
            for (const Vec2 &p : edgeMidpoints)
                square(p, 4.5);
        });
    }
    gs_blend_state_pop();
    gs_matrix_pop();
    gs_projection_pop();
    gs_viewport_pop();

    obs_source_release(source);
    obs_source_release(filter);
}

bool PinFXPreviewOverlay::eventFilter(QObject *watched, QEvent *event)
{
    if (event->type() == QEvent::FocusIn) {
        if (watched == effectFilterList.data())
            activeFilterList = effectFilterList;
        else if (watched == asyncFilterList.data())
            activeFilterList = asyncFilterList;
        if (watched == effectFilterList.data() || watched == asyncFilterList.data())
            tick();
    }
    if (watched == displayWindow && event->type() == QEvent::PlatformSurface) {
        auto *surfaceEvent = static_cast<QPlatformSurfaceEvent *>(event);
        if (surfaceEvent->surfaceEventType() ==
            QPlatformSurfaceEvent::SurfaceAboutToBeDestroyed) {
            // Remove our callback before OBS destroys the native display and its callback list.
            detachDrawCallback();
            return false;
        }
    }

    if (watched != displayWidget)
        return QObject::eventFilter(watched, event);

    {
        std::lock_guard<std::mutex> lock(stateMutex);
        if (!editMode || !filterSelected)
            return QObject::eventFilter(watched, event);
    }

    if (event->type() == QEvent::Leave) {
        hoveringEdge = false;
        hoveringCorner = false;
        shiftCursorTimer.stop();
        if (draggingEdge < 0 && draggingCorner < 0 && !draggingWhole)
            displayWidget->unsetCursor();
        return QObject::eventFilter(watched, event);
    }

    if (event->type() == QEvent::MouseButtonPress) {
        auto *mouse = static_cast<QMouseEvent *>(event);
        if (mouse->button() != Qt::LeftButton)
            return false;

        obs_source_t *filter = nullptr;
        obs_source_t *source = nullptr;
        {
            std::lock_guard<std::mutex> lock(stateMutex);
            if (filterSource)
                filter = obs_weak_source_get_source(filterSource);
            if (targetSource)
                source = obs_weak_source_get_source(targetSource);
        }
        if (!filter || !source) {
            if (filter)
                obs_source_release(filter);
            if (source)
                obs_source_release(source);
            return false;
        }

        const double dpr = displayWidget->devicePixelRatioF();
        const double px = mouse->position().x() * dpr;
        const double py = mouse->position().y() * dpr;
        const uint32_t dw = (uint32_t)std::max(1.0, displayWidget->width() * dpr);
        const uint32_t dh = (uint32_t)std::max(1.0, displayWidget->height() * dpr);
        const Rect canvas = fittedImageRect(obs_source_get_base_width(source),
                                            obs_source_get_base_height(source), dw, dh);
        const Rect r = insetImageRect(canvas, kPreviewFrameThickness);
        const Corners corners = readCorners(filter);
        obs_data_t *settings = obs_source_get_settings(filter);
        const double zoom = std::clamp(obs_data_get_double(settings, "zoom"), 0.1, 1.0);
        const double rotation = obs_data_get_double(settings, "rotation");
        obs_data_release(settings);

        double homography[8];
        if (!solveHomography(corners, homography)) {
            obs_source_release(source);
            obs_source_release(filter);
            return false;
        }
        const double inset = (1.0 - zoom) * 0.5;
        const uint32_t sourceW = obs_source_get_base_width(source);
        const uint32_t sourceH = obs_source_get_base_height(source);
        const Point sourceCorners[4] = {
            rotateSourcePoint(inset, inset, rotation, zoom, sourceW, sourceH),
            rotateSourcePoint(1.0-inset, inset, rotation, zoom, sourceW, sourceH),
            rotateSourcePoint(1.0-inset, 1.0-inset, rotation, zoom, sourceW, sourceH),
            rotateSourcePoint(inset, 1.0-inset, rotation, zoom, sourceW, sourceH)
        };
        const Point imageCorners[4] = {
            mapPoint(homography,sourceCorners[0].x,sourceCorners[0].y),
            mapPoint(homography,sourceCorners[1].x,sourceCorners[1].y),
            mapPoint(homography,sourceCorners[2].x,sourceCorners[2].y),
            mapPoint(homography,sourceCorners[3].x,sourceCorners[3].y)
        };
        Vec2 visibleCorners[4];
        double best = 17.0*dpr*17.0*dpr;
        int hit = -1;
        for(int i=0;i<4;++i) {
            const double x=r.x+imageCorners[i].x*r.w;
            const double y=r.y+imageCorners[i].y*r.h;
            visibleCorners[i]={x,y};
            const double dx=x-px, dy=y-py, distance=dx*dx+dy*dy;
            if(distance<best){best=distance;hit=i;}
        }

        if (hit >= 0) {
            draggingCorner = hit;
            draggingEdge = -1;
            draggingWhole = false;
            displayWidget->setFocusPolicy(Qt::StrongFocus);
            displayWidget->setFocus(Qt::MouseFocusReason);
            displayWidget->grabMouse();
            obs_source_release(source);
            obs_source_release(filter);
            mouse->accept();
            return true;
        }

        int edgeHit = -1;
        best = 12.0*dpr*12.0*dpr;
        for (int i=0;i<4;++i) {
            const Vec2 midpoint{
                (visibleCorners[i].x+visibleCorners[(i+1)%4].x)*0.5,
                (visibleCorners[i].y+visibleCorners[(i+1)%4].y)*0.5
            };
            const double dx=midpoint.x-px, dy=midpoint.y-py;
            const double distance=dx*dx+dy*dy;
            if (distance<best) {
                best=distance;
                edgeHit=i;
            }
        }
        if (edgeHit >= 0) {
            draggingCorner = -1;
            draggingEdge = edgeHit;
            draggingWhole = false;
            dragStartCorners = {{corners[0].x, corners[0].y,
                                 corners[1].x, corners[1].y,
                                 corners[2].x, corners[2].y,
                                 corners[3].x, corners[3].y}};
            dragStartX = (px-r.x)/r.w;
            dragStartY = (py-r.y)/r.h;
            // Set the correct cursor immediately, including when Shift was
            // already held before the edge drag started.
            const Vec2 edgeVector{
                visibleCorners[(edgeHit+1)%4].x-visibleCorners[edgeHit].x,
                visibleCorners[(edgeHit+1)%4].y-visibleCorners[edgeHit].y
            };
            const double edgeLength=std::hypot(edgeVector.x,edgeVector.y);
            if (edgeLength>1.0e-8) {
                const double tx=edgeVector.x/edgeLength;
                const double ty=edgeVector.y/edgeLength;
                const bool alongEdge =
                    (QApplication::queryKeyboardModifiers() & Qt::ShiftModifier) != 0;
                const double axisX=alongEdge ? tx : -ty;
                const double axisY=alongEdge ? ty : tx;
                edgeNormalCursor = std::abs(-ty)>=std::abs(tx)
                    ? Qt::SizeHorCursor : Qt::SizeVerCursor;
                edgeShiftCursor = std::abs(tx)>=std::abs(ty)
                    ? Qt::SizeHorCursor : Qt::SizeVerCursor;
                shiftCursorShiftDown = alongEdge;
                displayWidget->setCursor(
                    shiftCursorShiftDown ? edgeShiftCursor : edgeNormalCursor);
            }
            shiftCursorTimer.start();
            displayWidget->grabMouse();
            obs_source_release(source);
            obs_source_release(filter);
            mouse->accept();
            return true;
        }

        if (pointInQuad({px, py}, visibleCorners)) {
            draggingCorner = -1;
            draggingWhole = true;
            dragStartCorners = {{corners[0].x, corners[0].y,
                                 corners[1].x, corners[1].y,
                                 corners[2].x, corners[2].y,
                                 corners[3].x, corners[3].y}};
            dragStartX = (px - r.x) / r.w;
            dragStartY = (py - r.y) / r.h;
            displayWidget->grabMouse();
            obs_source_release(source);
            obs_source_release(filter);
            mouse->accept();
            return true;
        }

        obs_source_release(source);
        obs_source_release(filter);
        return false;
    }

    if (event->type() == QEvent::MouseMove &&
        draggingCorner < 0 && draggingEdge < 0 && !draggingWhole) {
        auto *mouse = static_cast<QMouseEvent *>(event);
        obs_source_t *filter = nullptr;
        obs_source_t *source = nullptr;
        {
            std::lock_guard<std::mutex> lock(stateMutex);
            if (filterSource)
                filter = obs_weak_source_get_source(filterSource);
            if (targetSource)
                source = obs_weak_source_get_source(targetSource);
        }
        if (!filter || !source) {
            if (filter)
                obs_source_release(filter);
            if (source)
                obs_source_release(source);
            hoveringEdge = false;
            hoveringCorner = false;
            shiftCursorTimer.stop();
            displayWidget->unsetCursor();
            return QObject::eventFilter(watched, event);
        }

        const double dpr = displayWidget->devicePixelRatioF();
        const double px = mouse->position().x() * dpr;
        const double py = mouse->position().y() * dpr;
        const uint32_t dw = (uint32_t)std::max(1.0, displayWidget->width() * dpr);
        const uint32_t dh = (uint32_t)std::max(1.0, displayWidget->height() * dpr);
        const Rect canvas = fittedImageRect(obs_source_get_base_width(source),
                                            obs_source_get_base_height(source), dw, dh);
        const Rect r = insetImageRect(canvas, kPreviewFrameThickness);
        const Corners corners = readCorners(filter);
        obs_data_t *settings = obs_source_get_settings(filter);
        const double zoom = std::clamp(obs_data_get_double(settings, "zoom"), 0.1, 1.0);
        const double rotation = obs_data_get_double(settings, "rotation");
        obs_data_release(settings);
        double h[8];
        if (!solveHomography(corners, h)) {
            displayWidget->unsetCursor();
        } else {
            const double inset = (1.0 - zoom) * 0.5;
            const uint32_t sourceW = obs_source_get_base_width(source);
            const uint32_t sourceH = obs_source_get_base_height(source);
            const Point uv[4] = {
                rotateSourcePoint(inset,inset,rotation,zoom,sourceW,sourceH),
                rotateSourcePoint(1.0-inset,inset,rotation,zoom,sourceW,sourceH),
                rotateSourcePoint(1.0-inset,1.0-inset,rotation,zoom,sourceW,sourceH),
                rotateSourcePoint(inset,1.0-inset,rotation,zoom,sourceW,sourceH)
            };
            Vec2 p[4];
            for (int i=0;i<4;++i) {
                const Point q=mapPoint(h,uv[i].x,uv[i].y);
                p[i]={r.x+q.x*r.w,r.y+q.y*r.h};
            }

            bool onCorner=false;
            for (const Vec2 &q : p) {
                const double dx=q.x-px, dy=q.y-py;
                if (dx*dx+dy*dy <= 17.0*dpr*17.0*dpr) {
                    onCorner=true;
                    break;
                }
            }

            int onEdge=-1;
            double best=12.0*dpr*12.0*dpr;
            for (int i=0;i<4;++i) {
                const Vec2 mid{(p[i].x+p[(i+1)%4].x)*0.5,
                               (p[i].y+p[(i+1)%4].y)*0.5};
                const double dx=mid.x-px, dy=mid.y-py;
                const double distance=dx*dx+dy*dy;
                if (distance<best) {
                    best=distance;
                    onEdge=i;
                }
            }

            if (onCorner) {
                hoveringEdge = false;
                hoveringCorner = true;
                shiftCursorTimer.start();
                const Qt::KeyboardModifiers modifiers =
                    QApplication::queryKeyboardModifiers();
                const bool shiftDown = (modifiers & Qt::ShiftModifier) != 0;
                const bool altDown = (modifiers & Qt::AltModifier) != 0;
                if (shiftDown && !altDown)
                    displayWidget->setCursor(Qt::SizeHorCursor);
                else if (altDown && !shiftDown)
                    displayWidget->setCursor(Qt::SizeVerCursor);
                else
                    displayWidget->setCursor(Qt::CrossCursor);
            } else if (onEdge>=0) {
                hoveringCorner = false;
                const Vec2 edge{p[(onEdge+1)%4].x-p[onEdge].x,
                                p[(onEdge+1)%4].y-p[onEdge].y};
                const double length = std::hypot(edge.x, edge.y);
                if (length > 1.0e-8) {
                    const double tx=edge.x/length;
                    const double ty=edge.y/length;
                    edgeNormalCursor = std::abs(-ty)>=std::abs(tx)
                        ? Qt::SizeHorCursor : Qt::SizeVerCursor;
                    edgeShiftCursor = std::abs(tx)>=std::abs(ty)
                        ? Qt::SizeHorCursor : Qt::SizeVerCursor;
                    hoveringEdge = true;
                    shiftCursorTimer.start();
                    shiftCursorShiftDown =
                        (QApplication::queryKeyboardModifiers() & Qt::ShiftModifier) != 0;
                    displayWidget->setCursor(
                        shiftCursorShiftDown ? edgeShiftCursor : edgeNormalCursor);
                }
            } else if (pointInQuad({px,py},p)) {
                hoveringEdge = false;
                hoveringCorner = false;
                shiftCursorTimer.stop();
                displayWidget->setCursor(Qt::PointingHandCursor);
            } else {
                hoveringEdge = false;
                hoveringCorner = false;
                shiftCursorTimer.stop();
                displayWidget->unsetCursor();
            }
        }
        obs_source_release(source);
        obs_source_release(filter);
        return QObject::eventFilter(watched, event);
    }

    // Arrow keys nudge the selected corner while the left mouse button
    // remains held down on that corner handle.
    if (event->type() == QEvent::KeyPress && draggingCorner >= 0 &&
        (QApplication::mouseButtons() & Qt::LeftButton)) {
        auto *key = static_cast<QKeyEvent *>(event);
        double dx = 0.0, dy = 0.0;
        switch (key->key()) {
        case Qt::Key_Left:  dx = -1.0; break;
        case Qt::Key_Right: dx =  1.0; break;
        case Qt::Key_Up:    dy = -1.0; break;
        case Qt::Key_Down:  dy =  1.0; break;
        default: return QObject::eventFilter(watched, event);
        }

        obs_source_t *filter = nullptr;
        obs_source_t *source = nullptr;
        {
            std::lock_guard<std::mutex> lock(stateMutex);
            if (filterSource) filter = obs_weak_source_get_source(filterSource);
            if (targetSource) source = obs_weak_source_get_source(targetSource);
        }
        if (!filter || !source) {
            if (filter) obs_source_release(filter);
            if (source) obs_source_release(source);
            return true;
        }

        const double dpr = displayWidget->devicePixelRatioF();
        const uint32_t dw = (uint32_t)std::max(1.0, displayWidget->width() * dpr);
        const uint32_t dh = (uint32_t)std::max(1.0, displayWidget->height() * dpr);
        const Rect canvas = fittedImageRect(obs_source_get_base_width(source),
                                            obs_source_get_base_height(source), dw, dh);
        const Rect r = insetImageRect(canvas, kPreviewFrameThickness);
        obs_data_t *settings = obs_source_get_settings(filter);
        const double zoom = std::clamp(obs_data_get_double(settings, "zoom"), 0.1, 1.0);
        const double rotation = obs_data_get_double(settings, "rotation");
        obs_data_release(settings);

        Corners corners = readCorners(filter);
        double homography[8];
        if (r.w > 0.0 && r.h > 0.0 && solveHomography(corners, homography)) {
            const uint32_t sourceW = obs_source_get_base_width(source);
            const uint32_t sourceH = obs_source_get_base_height(source);
            const double inset = (1.0 - zoom) * 0.5;
            const Point inner[4] = {
                rotateSourcePoint(inset, inset, rotation, zoom, sourceW, sourceH),
                rotateSourcePoint(1.0-inset, inset, rotation, zoom, sourceW, sourceH),
                rotateSourcePoint(1.0-inset, 1.0-inset, rotation, zoom, sourceW, sourceH),
                rotateSourcePoint(inset, 1.0-inset, rotation, zoom, sourceW, sourceH)
            };
            Corners visible{};
            for (int i = 0; i < 4; ++i) {
                const Point p = mapPoint(homography, inner[i].x, inner[i].y);
                visible[i] = {p.x, p.y};
            }
            Corners candidate = visible;
            candidate[draggingCorner].x += dx / r.w;
            candidate[draggingCorner].y += dy / r.h;
            const Corners limited = constrainCornerMove(visible, candidate, 0.0, 0.0);

            const Point unit[4] = {{0,0},{1,0},{1,1},{0,1}};
            Point src[4], dst[4];
            for (int i = 0; i < 4; ++i) {
                src[i] = inner[i];
                dst[i] = {limited[i].x, limited[i].y};
            }
            double adjusted[8];
            if (solveHomographyFromPoints(src, dst, adjusted)) {
                for (int i = 0; i < 4; ++i) {
                    const Point p = mapPoint(adjusted, unit[i].x, unit[i].y);
                    corners[i] = {p.x, p.y};
                }
                writeCorners(filter, corners);

                // Keep the physical mouse cursor attached to the moved handle.
                // Convert the constrained preview-pixel position back to the
                // widget's logical coordinates before mapping it to screen space.
                const QPoint localCursor(
                    qRound((r.x + limited[draggingCorner].x * r.w) / dpr),
                    qRound((r.y + limited[draggingCorner].y * r.h) / dpr));
                QCursor::setPos(displayWidget->mapToGlobal(localCursor));
                displayWidget->update();
            }
        }
        obs_source_release(source);
        obs_source_release(filter);
        key->accept();
        return true;
    }

    if (event->type() == QEvent::MouseMove &&
        (draggingCorner >= 0 || draggingEdge >= 0 || draggingWhole)) {
        auto *mouse = static_cast<QMouseEvent *>(event);
        obs_source_t *filter = nullptr;
        obs_source_t *source = nullptr;
        {
            std::lock_guard<std::mutex> lock(stateMutex);
            if (filterSource)
                filter = obs_weak_source_get_source(filterSource);
            if (targetSource)
                source = obs_weak_source_get_source(targetSource);
        }
        if (!filter || !source) {
            if (filter)
                obs_source_release(filter);
            if (source)
                obs_source_release(source);
            return true;
        }

        const Qt::KeyboardModifiers activeModifiers =
            QApplication::queryKeyboardModifiers();
        const bool shiftHeld = (activeModifiers & Qt::ShiftModifier) != 0;
        const bool altHeld = (activeModifiers & Qt::AltModifier) != 0;
        const double dpr = displayWidget->devicePixelRatioF();
        const uint32_t dw = (uint32_t)std::max(1.0, displayWidget->width() * dpr);
        const uint32_t dh = (uint32_t)std::max(1.0, displayWidget->height() * dpr);
        const Rect canvas = fittedImageRect(obs_source_get_base_width(source),
                                            obs_source_get_base_height(source), dw, dh);
        const Rect r = insetImageRect(canvas, kPreviewFrameThickness);
        obs_data_t *settings = obs_source_get_settings(filter);
        const double zoom = std::clamp(obs_data_get_double(settings, "zoom"), 0.1, 1.0);
        const double rotation = obs_data_get_double(settings, "rotation");
        obs_data_release(settings);
        const uint32_t sourceW = obs_source_get_base_width(source);
        const uint32_t sourceH = obs_source_get_base_height(source);
        if (r.w > 0.0 && r.h > 0.0 && draggingWhole) {
            const double currentX = (mouse->position().x() * dpr - r.x) / r.w;
            const double currentY = (mouse->position().y() * dpr - r.y) / r.h;
            double dx = currentX - dragStartX;
            double dy = currentY - dragStartY;

            // Constrain the translated quad by its visible, zoomed bounds.
            // The stored corners describe the full source quad; at reduced
            // zoom the displayed image occupies only the inset homography.
            Corners startCorners{};
            for (int i = 0; i < 4; ++i) {
                startCorners[i] = {dragStartCorners[i * 2],
                                   dragStartCorners[i * 2 + 1]};
            }

            double minX = startCorners[0].x, maxX = startCorners[0].x;
            double minY = startCorners[0].y, maxY = startCorners[0].y;
            double startHomography[8];
            if (solveHomography(startCorners, startHomography)) {
                const double inset = (1.0 - zoom) * 0.5;
                const Point uv[4] = {
                    rotateSourcePoint(inset,inset,rotation,zoom,sourceW,sourceH),
                    rotateSourcePoint(1.0-inset,inset,rotation,zoom,sourceW,sourceH),
                    rotateSourcePoint(1.0-inset,1.0-inset,rotation,zoom,sourceW,sourceH),
                    rotateSourcePoint(inset,1.0-inset,rotation,zoom,sourceW,sourceH)
                };
                const Point visible[4] = {
                    mapPoint(startHomography, uv[0].x, uv[0].y),
                    mapPoint(startHomography, uv[1].x, uv[1].y),
                    mapPoint(startHomography, uv[2].x, uv[2].y),
                    mapPoint(startHomography, uv[3].x, uv[3].y)
                };
                minX = maxX = visible[0].x;
                minY = maxY = visible[0].y;
                for (int i = 1; i < 4; ++i) {
                    minX = std::min(minX, visible[i].x);
                    maxX = std::max(maxX, visible[i].x);
                    minY = std::min(minY, visible[i].y);
                    maxY = std::max(maxY, visible[i].y);
                }
            } else {
                for (int i = 1; i < 4; ++i) {
                    minX = std::min(minX, startCorners[i].x);
                    maxX = std::max(maxX, startCorners[i].x);
                    minY = std::min(minY, startCorners[i].y);
                    maxY = std::max(maxY, startCorners[i].y);
                }
            }
            // Whole-source dragging must reach the exact canvas edges.
            // No safety inset: the visible quad may touch x/y = 0 or 1.
            constexpr double marginX = 0.0;
            constexpr double marginY = 0.0;
            const double minDx = marginX - minX, maxDx = 1.0 - marginX - maxX;
            const double minDy = marginY - minY, maxDy = 1.0 - marginY - maxY;
            {
                auto constrainAxis = [](double delta, double minDelta,
                                         double maxDelta, double currentMin,
                                         double currentMax, double margin,
                                         double upperMargin) {
                    if (minDelta <= maxDelta)
                        return std::clamp(delta, minDelta, maxDelta);
                    // The quad is already wider/taller than the permitted
                    // canvas area. Do not freeze it: allow motion back from
                    // whichever boundary the requested direction approaches.
                    if (currentMin < margin && delta < 0.0)
                        return 0.0;
                    if (currentMax > upperMargin && delta > 0.0)
                        return 0.0;
                    return delta;
                };
                dx = constrainAxis(dx, minDx, maxDx, minX, maxX,
                                   marginX, 1.0-marginX);
                dy = constrainAxis(dy, minDy, maxDy, minY, maxY,
                                   marginY, 1.0-marginY);
            }

            Corners moved{};
            for (int i = 0; i < 4; ++i) {
                moved[i] = {dragStartCorners[i * 2] + dx,
                            dragStartCorners[i * 2 + 1] + dy};
            }
            writeCorners(filter, moved);
            if (displayWidget)
                displayWidget->update();
        } else if (r.w > 0.0 && r.h > 0.0 && draggingEdge >= 0) {
            const Corners corners = readCorners(filter);
            const double currentX = (mouse->position().x()*dpr-r.x)/r.w;
            const double currentY = (mouse->position().y()*dpr-r.y)/r.h;
            const double rawDx = currentX-dragStartX;
            const double rawDy = currentY-dragStartY;
            const double inset=(1.0-zoom)*0.5;
            const Point inner[4]={
                rotateSourcePoint(inset,inset,rotation,zoom,sourceW,sourceH),
                rotateSourcePoint(1.0-inset,inset,rotation,zoom,sourceW,sourceH),
                rotateSourcePoint(1.0-inset,1.0-inset,rotation,zoom,sourceW,sourceH),
                rotateSourcePoint(inset,1.0-inset,rotation,zoom,sourceW,sourceH)
            };
            Corners startCorners{}, visible{}, candidate{};
            for (int i=0;i<4;++i)
                startCorners[i]={dragStartCorners[i*2],dragStartCorners[i*2+1]};
            double startHomography[8];
            if (solveHomography(startCorners,startHomography)) {
                for (int i=0;i<4;++i) {
                    const Point p=mapPoint(startHomography,inner[i].x,inner[i].y);
                    visible[i]={p.x,p.y};
                }
                candidate=visible;
                const int next=(draggingEdge+1)%4;
                // Default: move perpendicular to the edge. With Shift:
                // move parallel to the edge. The modifier is checked live,
                // so it can be pressed/released during an active drag.
                const Vec2 edgeVector{
                    (visible[next].x-visible[draggingEdge].x)*r.w,
                    (visible[next].y-visible[draggingEdge].y)*r.h
                };
                const double edgeLength=std::hypot(edgeVector.x,edgeVector.y);
                double axisX = 0.0;
                double axisY = 0.0;
                if (edgeLength>1.0e-8) {
                    const double tx=edgeVector.x/edgeLength;
                    const double ty=edgeVector.y/edgeLength;
                    const bool alongEdge = shiftHeld;
                    axisX=alongEdge ? tx : -ty;
                    axisY=alongEdge ? ty : tx;

                    // Keep the cursor aligned with the active movement axis:
                    // normal drag = perpendicular cursor, Shift drag = parallel cursor.
                    edgeNormalCursor = std::abs(-ty) >= std::abs(tx)
                        ? Qt::SizeHorCursor : Qt::SizeVerCursor;
                    edgeShiftCursor = std::abs(tx) >= std::abs(ty)
                        ? Qt::SizeHorCursor : Qt::SizeVerCursor;
                    shiftCursorShiftDown = shiftHeld;
                    displayWidget->setCursor(
                        shiftHeld ? edgeShiftCursor : edgeNormalCursor);

                    const double distance=(rawDx*r.w)*axisX+
                                          (rawDy*r.h)*axisY;
                    const double dx=axisX*distance/r.w;
                    const double dy=axisY*distance/r.h;
                    for (const int index : {draggingEdge,next}) {
                        candidate[index].x+=dx;
                        candidate[index].y+=dy;
                    }
                }
                // Edge handles, like corner handles, may reach the exact
                // source boundary. No hidden 7.5 px safety inset.
                constexpr double marginX = 0.0;
                constexpr double marginY = 0.0;
                const Corners limited=constrainEdgeMove(
                    visible,candidate,draggingEdge,marginX,marginY);
                Point src[4],dst[4];
                for (int i=0;i<4;++i) {
                    src[i]=inner[i];
                    dst[i]={limited[i].x,limited[i].y};
                }
                double adjusted[8];
                const bool homographySolved =
                    solveHomographyFromPoints(src,dst,adjusted);
                if (homographySolved) {
                    const Point unit[4]={{0,0},{1,0},{1,1},{0,1}};
                    Corners updated{};
                    for (int i=0;i<4;++i) {
                        const Point p=mapPoint(adjusted,unit[i].x,unit[i].y);
                        updated[i]={p.x,p.y};
                    }
                    writeCorners(filter,updated);
                }
            }
            if (displayWidget)
                displayWidget->update();
        } else if (r.w > 0.0 && r.h > 0.0 && draggingCorner >= 0) {
            Corners corners = readCorners(filter);
            // Shift changes the interaction mode, never the canvas bounds.
            const double rawTargetX = (mouse->position().x()*dpr-r.x)/r.w;
            const double rawTargetY = (mouse->position().y()*dpr-r.y)/r.h;
            const double targetX = std::clamp(rawTargetX,0.0,1.0);
            const double targetY = std::clamp(rawTargetY,0.0,1.0);
            const double inset=(1.0-zoom)*0.5;
            const Point inner[4]={
                rotateSourcePoint(inset,inset,rotation,zoom,sourceW,sourceH),
                rotateSourcePoint(1.0-inset,inset,rotation,zoom,sourceW,sourceH),
                rotateSourcePoint(1.0-inset,1.0-inset,rotation,zoom,sourceW,sourceH),
                rotateSourcePoint(inset,1.0-inset,rotation,zoom,sourceW,sourceH)
            };
            const Point unit[4]={{0,0},{1,0},{1,1},{0,1}};
            double currentHomography[8];
            if (solveHomography(corners,currentHomography)) {
                // Drag in visible-handle space. The three untouched handles
                // remain exactly where they are, including at reduced zoom.
                Corners visible{}, candidate{};
                for (int i=0;i<4;++i) {
                    const Point p=mapPoint(currentHomography,inner[i].x,inner[i].y);
                    visible[i]={p.x,p.y};
                }
                candidate=visible;
                // Corner handles must be able to reach the exact source
                // boundaries. A nonzero safety margin leaves a visible gap
                // between the transformed image and the OBS source bounds.
                constexpr double marginX = 0.0;
                constexpr double marginY = 0.0;
                // On circular corner handles, Shift locks vertical
                // movement (horizontal only); Alt locks horizontal movement
                // (vertical only). If both are held, the corner stays fixed.
                double cornerTargetX = targetX;
                double cornerTargetY = targetY;
                if (shiftHeld)
                    cornerTargetY = visible[draggingCorner].y;
                if (altHeld)
                    cornerTargetX = visible[draggingCorner].x;
                candidate[draggingCorner]={
                    std::clamp(cornerTargetX,marginX,1.0-marginX),
                    std::clamp(cornerTargetY,marginY,1.0-marginY)
                };

                // The shared constraint keeps all four visible corners inside
                // the source bounds and preserves a valid, non-inverted quad.
                const Corners limited=constrainCornerMove(
                    visible,candidate,marginX,marginY);

                Point src[4],dst[4];
                for (int i=0;i<4;++i) {
                    src[i]=inner[i];
                    dst[i]={limited[i].x,limited[i].y};
                }

                double adjusted[8];
                const bool homographySolved =
                    solveHomographyFromPoints(src,dst,adjusted);
                if (homographySolved) {
                    Corners updated=corners;
                    for (int i=0;i<4;++i) {
                        const Point p=mapPoint(adjusted,unit[i].x,unit[i].y);
                        updated[i]={p.x,p.y};
                    }
                    writeCorners(filter,updated);
                }
            }
            if (displayWidget)
                displayWidget->update();
        }
        obs_source_release(source);
        obs_source_release(filter);
        mouse->accept();
        return true;
    }

    if (event->type() == QEvent::MouseButtonRelease &&
        (draggingCorner >= 0 || draggingEdge >= 0 || draggingWhole)) {
        auto *mouse = static_cast<QMouseEvent *>(event);
        if (mouse->button() == Qt::LeftButton) {
            
            draggingCorner = -1;
            draggingEdge = -1;
            draggingWhole = false;
            if (displayWidget) {
                displayWidget->releaseMouse();
                displayWidget->unsetCursor();
            }
            mouse->accept();
            return true;
        }
    }

    return QObject::eventFilter(watched, event);
}
