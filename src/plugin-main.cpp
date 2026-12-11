#include <obs-module.h>
#include <obs.h>
#include <obs-source.h>
#include <obs-properties.h>
#include <obs-frontend-api.h>
#include <QApplication>
#include <QCoreApplication>
#include <QMetaObject>
#include <atomic>
#include <array>
#include <algorithm>
#include <cmath>
#include "pinfx-preview-overlay.hpp"

OBS_DECLARE_MODULE()
#ifndef PLUGIN_BUILD_VERSION
#define PLUGIN_BUILD_VERSION "development"
#endif

namespace {
struct PinFXFilter {
    obs_source_t *filterSource=nullptr;
    gs_texrender_t *render=nullptr;
    gs_texrender_t *antialiasRender=nullptr;
    std::atomic_bool editMode{false};
    std::atomic<obs_source_t*> lastParent{nullptr};
    std::atomic_bool lastEditMode{false};
    std::atomic_bool stateSent{false};
    std::array<float,8> corners{{0,0,1,0,1,1,0,1}};
    float zoom=1.0f;
    float rotation=0.0f;
    uint32_t guideColor=0xFFFFD11A;
    bool mirrorVertical=false;
    bool mirrorHorizontal=false;
    bool processedFrame=false;
    enum gs_color_space space=GS_CS_SRGB;
};
PinFXPreviewOverlay *previewOverlay=nullptr;
std::atomic_uint64_t overlayGeneration{0};
const char *pinfx_filter_name(void*){return "3D Corner Pin FX";}

void queue_overlay_target(obs_source_t *parent,bool clear){
    obs_weak_source_t *weak=parent?obs_source_get_weak_source(parent):nullptr;
    QCoreApplication *app=QCoreApplication::instance();
    if(!app){if(weak)obs_weak_source_release(weak);return;}
    const uint64_t generation=overlayGeneration.load();
    const bool ok=QMetaObject::invokeMethod(app,[weak,clear,generation]{
        obs_source_t *source=weak?obs_weak_source_get_source(weak):nullptr;
        if(previewOverlay&&source&&generation==overlayGeneration.load()){
            if(clear)previewOverlay->clearEditTarget(source);
            else previewOverlay->setEditTarget(source,true);
        }
        if(source)obs_source_release(source);
        if(weak)obs_weak_source_release(weak);
    },Qt::QueuedConnection);
    if(!ok&&weak)obs_weak_source_release(weak);
}
void queue_overlay_filter(obs_source_t *filter){
    obs_weak_source_t *weak=filter?obs_source_get_weak_source(filter):nullptr;
    QCoreApplication *app=QCoreApplication::instance();
    if(!app){if(weak)obs_weak_source_release(weak);return;}
    const uint64_t generation=overlayGeneration.load();
    const bool ok=QMetaObject::invokeMethod(app,[weak,generation]{
        obs_source_t *source=weak?obs_weak_source_get_source(weak):nullptr;
        if(previewOverlay&&source&&generation==overlayGeneration.load()){
            obs_source_t *parent=obs_filter_get_parent(source);
            if(parent)previewOverlay->setEditTarget(parent,true);
        }
        if(source)obs_source_release(source);
        if(weak)obs_weak_source_release(weak);
    },Qt::QueuedConnection);
    if(!ok&&weak)obs_weak_source_release(weak);
}
void load_transform(PinFXFilter *c,obs_data_t *s){
    const char *keys[4][2]={{"corner_tl_x","corner_tl_y"},{"corner_tr_x","corner_tr_y"},
                            {"corner_br_x","corner_br_y"},{"corner_bl_x","corner_bl_y"}};
    for(int i=0;i<4;i++){c->corners[i*2]=(float)obs_data_get_double(s,keys[i][0]);c->corners[i*2+1]=(float)obs_data_get_double(s,keys[i][1]);}
    c->zoom=(float)obs_data_get_double(s,"zoom");
    c->rotation=(float)obs_data_get_double(s,"rotation");
    c->guideColor=(uint32_t)obs_data_get_int(s,"guide_color");
    c->mirrorVertical=obs_data_get_bool(s,"mirror_vertical");
    c->mirrorHorizontal=obs_data_get_bool(s,"mirror_horizontal");
}
void *pinfx_filter_create(obs_data_t *s,obs_source_t *source){
    auto*c=new PinFXFilter;
    c->filterSource=source;
    c->editMode=true;
    load_transform(c,s);
    // Resolve the filter parent after OBS has completed filter insertion.
    queue_overlay_filter(source);
    return c;
}
void pinfx_filter_destroy(void *data){
    auto*c=static_cast<PinFXFilter*>(data);
    if(c->render || c->antialiasRender){obs_enter_graphics();if(c->render)gs_texrender_destroy(c->render);if(c->antialiasRender)gs_texrender_destroy(c->antialiasRender);obs_leave_graphics();}
    delete c;
}
void pinfx_filter_remove(void*,obs_source_t *parent){if(parent)queue_overlay_target(parent,true);}
bool pinfx_toggle_mirror_vertical(obs_properties_t *, obs_property_t *, void *data)
{
    auto *c=static_cast<PinFXFilter *>(data);
    if (!c || !c->filterSource)
        return false;
    obs_data_t *settings=obs_source_get_settings(c->filterSource);
    obs_data_set_bool(settings,"mirror_vertical",
                      !obs_data_get_bool(settings,"mirror_vertical"));
    obs_source_update(c->filterSource,settings);
    obs_data_release(settings);
    return false;
}
bool pinfx_toggle_mirror_horizontal(obs_properties_t *, obs_property_t *, void *data)
{
    auto *c=static_cast<PinFXFilter *>(data);
    if (!c || !c->filterSource)
        return false;
    obs_data_t *settings=obs_source_get_settings(c->filterSource);
    obs_data_set_bool(settings,"mirror_horizontal",
                      !obs_data_get_bool(settings,"mirror_horizontal"));
    obs_source_update(c->filterSource,settings);
    obs_data_release(settings);
    return false;
}
bool pinfx_rotate_ccw(obs_properties_t *, obs_property_t *, void *data)
{
    auto *c=static_cast<PinFXFilter *>(data);
    if (!c || !c->filterSource)
        return false;
    obs_data_t *settings=obs_source_get_settings(c->filterSource);
    double angle=std::fmod(obs_data_get_double(settings,"rotation")-90.0+360.0,360.0);
    obs_data_set_double(settings,"rotation",angle);
    obs_source_update(c->filterSource,settings);
    obs_data_release(settings);
    return true;
}
bool pinfx_rotate_cw(obs_properties_t *, obs_property_t *, void *data)
{
    auto *c=static_cast<PinFXFilter *>(data);
    if (!c || !c->filterSource)
        return false;
    obs_data_t *settings=obs_source_get_settings(c->filterSource);
    double angle=std::fmod(obs_data_get_double(settings,"rotation")+90.0,360.0);
    obs_data_set_double(settings,"rotation",angle);
    obs_source_update(c->filterSource,settings);
    obs_data_release(settings);
    return true;
}
obs_properties_t *pinfx_filter_properties(void *data){
    obs_properties_t*p=obs_properties_create();
    // OBS renders this as a native, single-line information label below its preview.
    obs_property_t *shiftHint = obs_properties_add_text(
        p,"shift_hint","Hold SHIFT to move sides parallel.\nHold SHIFT or ALT to move corners in only one dimension.\nMove corners freely with the mouse; while holding a corner, use the arrow keys for precise 1-pixel adjustments.",OBS_TEXT_INFO);
    obs_property_text_set_info_type(shiftHint,OBS_TEXT_INFO_NORMAL);
    obs_property_text_set_info_word_wrap(shiftHint,false);
    obs_properties_t *guides = obs_properties_create();
    obs_properties_add_bool(guides,"show_guides","Show perspective guides inside image");
    obs_properties_add_color_alpha(guides,"guide_color","Perspective guide color");
    obs_properties_add_group(p,"guides","Perspective Guides",
                             OBS_GROUP_NORMAL,guides);
    obs_properties_add_float_slider(p,"zoom","Zoom",0.1,1.0,0.01);
    obs_properties_add_float_slider(p,"rotation","Rotation",0.0,360.0,0.1);
    // OBS' standard filter-properties API stacks buttons vertically; it has
    // no horizontal button-row control.
    obs_properties_t *transform = obs_properties_create();
    obs_properties_add_button2(transform,"rotate_ccw","-90°",
                               pinfx_rotate_ccw,data);
    obs_properties_add_button2(transform,"rotate_cw","+90°",
                               pinfx_rotate_cw,data);
    obs_properties_add_button2(transform,"mirror_horizontal","Flip H",
                               pinfx_toggle_mirror_horizontal,data);
    obs_properties_add_button2(transform,"mirror_vertical","Flip V",
                               pinfx_toggle_mirror_vertical,data);
    obs_properties_add_group(p,"transform","Standard Transformations",OBS_GROUP_NORMAL,transform);
    return p;
}
void pinfx_filter_defaults(obs_data_t*s){
    obs_data_set_default_double(s,"zoom",1.0);
    obs_data_set_default_double(s,"rotation",0.0);
    obs_data_set_default_int(s,"guide_color",0xFFFFD11A);
    obs_data_set_default_bool(s,"show_guides",false);
    obs_data_set_default_bool(s,"mirror_vertical",false);
    obs_data_set_default_bool(s,"mirror_horizontal",false);
    obs_data_set_default_double(s,"corner_tl_x",0);obs_data_set_default_double(s,"corner_tl_y",0);
    obs_data_set_default_double(s,"corner_tr_x",1);obs_data_set_default_double(s,"corner_tr_y",0);
    obs_data_set_default_double(s,"corner_br_x",1);obs_data_set_default_double(s,"corner_br_y",1);
    obs_data_set_default_double(s,"corner_bl_x",0);obs_data_set_default_double(s,"corner_bl_y",1);
}
void pinfx_filter_update(void*data,obs_data_t*s){
    auto*c=static_cast<PinFXFilter*>(data);
    c->editMode=true;
    load_transform(c,s);
    // Handles are always enabled; refresh the target whenever OBS updates the filter.
    queue_overlay_filter(c->filterSource);
}

struct Point { double x,y; };
bool solveHomography(const std::array<float,8>&q,double h[8]){
    const Point src[4]={{0,0},{1,0},{1,1},{0,1}};
    double a[8][9]{};
    for(int i=0;i<4;i++){
        const double u=src[i].x,v=src[i].y,x=q[i*2],y=q[i*2+1];
        const int r=i*2;
        a[r][0]=u;a[r][1]=v;a[r][2]=1;a[r][6]=-u*x;a[r][7]=-v*x;a[r][8]=x;
        a[r+1][3]=u;a[r+1][4]=v;a[r+1][5]=1;a[r+1][6]=-u*y;a[r+1][7]=-v*y;a[r+1][8]=y;
    }
    for(int col=0;col<8;col++){
        int pivot=col;
        for(int row=col+1;row<8;row++)if(std::abs(a[row][col])>std::abs(a[pivot][col]))pivot=row;
        if(std::abs(a[pivot][col])<1e-10)return false;
        if(pivot!=col)for(int j=col;j<9;j++)std::swap(a[pivot][j],a[col][j]);
        const double div=a[col][col];for(int j=col;j<9;j++)a[col][j]/=div;
        for(int row=0;row<8;row++)if(row!=col){const double f=a[row][col];for(int j=col;j<9;j++)a[row][j]-=f*a[col][j];}
    }
    for(int i=0;i<8;i++)h[i]=a[i][8];
    return true;
}
Point mapPoint(const double h[8],double u,double v){
    const double d=h[6]*u+h[7]*v+1.0;
    return {(h[0]*u+h[1]*v+h[2])/d,(h[3]*u+h[4]*v+h[5])/d};
}
void addVertex(double x,double y,double u,double v){
    gs_color(0xFFFFFFFF);
    gs_texcoord((float)u,(float)v,0);
    gs_vertex2f((float)x,(float)y);
}

const char *pinfx_get_tech_name_and_multiplier(enum gs_color_space currentSpace,
                                                     enum gs_color_space sourceSpace,
                                                     float *multiplier)
{
    const char *technique = "Draw";
    *multiplier = 1.0f;
    switch (sourceSpace) {
    case GS_CS_SRGB:
    case GS_CS_SRGB_16F:
        if (currentSpace == GS_CS_709_SCRGB) {
            technique = "DrawMultiply";
            *multiplier = obs_get_video_sdr_white_level() / 80.0f;
        }
        break;
    case GS_CS_709_EXTENDED:
        switch (currentSpace) {
        case GS_CS_SRGB:
        case GS_CS_SRGB_16F: technique = "DrawTonemap"; break;
        case GS_CS_709_SCRGB:
            technique = "DrawMultiply";
            *multiplier = obs_get_video_sdr_white_level() / 80.0f;
            break;
        default: break;
        }
        break;
    case GS_CS_709_SCRGB:
        switch (currentSpace) {
        case GS_CS_SRGB:
        case GS_CS_SRGB_16F:
            technique = "DrawMultiplyTonemap";
            *multiplier = 80.0f / obs_get_video_sdr_white_level();
            break;
        case GS_CS_709_EXTENDED:
            technique = "DrawMultiply";
            *multiplier = 80.0f / obs_get_video_sdr_white_level();
            break;
        default: break;
        }
    }
    return technique;
}


// Direct port of Exeldro's effect_3d_draw_frame().
// Perspective guides are drawn after the corner-pin mesh so they can extend
// beyond the transformed source rectangle.
struct PinFXPoint { double x, y; };
bool pinfx_clip_line(PinFXPoint a, PinFXPoint b, double width, double height,
                     PinFXPoint &outA, PinFXPoint &outB)
{
    const double dx=b.x-a.x, dy=b.y-a.y;
    double t0=0.0, t1=1.0;
    auto clip=[&](double p,double q) {
        if (std::abs(p)<1.0e-12) return q>=0.0;
        const double t=q/p;
        if (p<0.0) t0=std::max(t0,t); else t1=std::min(t1,t);
        return t0<=t1;
    };
    if (!clip(-dx,a.x) || !clip(dx,width-a.x) ||
        !clip(-dy,a.y) || !clip(dy,height-a.y)) return false;
    outA={a.x+t0*dx,a.y+t0*dy};
    outB={a.x+t1*dx,a.y+t1*dy};
    return true;
}

bool pinfx_intersect_canvas_line(double x0, double y0, double x1, double y1,
                                     double width, double height,
                                     PinFXPoint &outA, PinFXPoint &outB)
{
    const double dx = x1 - x0;
    const double dy = y1 - y0;
    if (!std::isfinite(dx) || !std::isfinite(dy) ||
        std::hypot(dx, dy) < 1.0e-9)
        return false;

    PinFXPoint hits[4];
    int count = 0;
    auto add = [&](double x, double y) {
        constexpr double eps = 1.0e-6;
        if (x < -eps || x > width + eps || y < -eps || y > height + eps)
            return;
        x = std::clamp(x, 0.0, width);
        y = std::clamp(y, 0.0, height);
        for (int i = 0; i < count; ++i) {
            if (std::hypot(hits[i].x - x, hits[i].y - y) < 1.0e-4)
                return;
        }
        if (count < 4)
            hits[count++] = {x, y};
    };

    if (std::abs(dx) > 1.0e-12) {
        double t = (0.0 - x0) / dx; add(0.0, y0 + t * dy);
        t = (width - x0) / dx; add(width, y0 + t * dy);
    }
    if (std::abs(dy) > 1.0e-12) {
        double t = (0.0 - y0) / dy; add(x0 + t * dx, 0.0);
        t = (height - y0) / dy; add(x0 + t * dx, height);
    }
    if (count < 2)
        return false;

    // In rare corner/tangent cases more than two candidates can survive;
    // choose the pair with the greatest separation across the canvas.
    double best = -1.0;
    int ia = 0, ib = 1;
    for (int i = 0; i < count; ++i) {
        for (int j = i + 1; j < count; ++j) {
            const double d = std::hypot(hits[j].x - hits[i].x,
                                        hits[j].y - hits[i].y);
            if (d > best) { best = d; ia = i; ib = j; }
        }
    }
    outA = hits[ia];
    outB = hits[ib];
    return best > 1.0e-4;
}

void pinfx_draw_extended_guides(const PinFXFilter *c, uint32_t width, uint32_t height)
{
    double h[8];
    if (!solveHomography(c->corners, h))
        return;

    // A projective transform maps each source edge to an exact straight line.
    // Intersect that line with the output canvas instead of approximating it
    // with an arbitrary +/-50,000-pixel segment.
    // The source is zoomed around its center before the homography is
    // applied (same transform as the image render path). Apply that exact
    // normalized-coordinate transform to all four source corners as well.
    const double zoom = std::clamp((double)c->zoom, 0.0, 1.0);
    const double inset = (1.0 - zoom) * 0.5;
    const double angle = (double)c->rotation * 0.017453292519943295;
    const double cs = std::cos(angle);
    const double sn = std::sin(angle);
    const double rotatedWidth = zoom * (std::abs(cs) * width + std::abs(sn) * height);
    const double rotatedHeight = zoom * (std::abs(sn) * width + std::abs(cs) * height);
    const double rotationFit = std::min({1.0,
        (double)width / std::max(rotatedWidth, 1.0),
        (double)height / std::max(rotatedHeight, 1.0)});
    auto rotateSourcePoint = [&](double u, double v) {
        // Rotate in source-pixel space, not normalized square space, so
        // non-square sources keep their correct geometry.
        const double x = (u - 0.5) * (double)width;
        const double y = (v - 0.5) * (double)height;
        const double rx = (cs*x - sn*y) * rotationFit;
        const double ry = (sn*x + cs*y) * rotationFit;
        return Point{0.5 + rx/(double)width, 0.5 + ry/(double)height};
    };
    const Point rotated[4] = {
        rotateSourcePoint(inset, inset),
        rotateSourcePoint(inset + zoom, inset),
        rotateSourcePoint(inset + zoom, inset + zoom),
        rotateSourcePoint(inset, inset + zoom)
    };
    const Point q[4] = {
        mapPoint(h, rotated[0].x, rotated[0].y),
        mapPoint(h, rotated[1].x, rotated[1].y),
        mapPoint(h, rotated[2].x, rotated[2].y),
        mapPoint(h, rotated[3].x, rotated[3].y)
    };

    // Guides are rendered into a 4x supersampled target. Add 8 target
    // pixels to make the final downsampled lines exactly 2 screen pixels thicker.
    const double thickness = std::max(2.0, std::min(width, height) / 700.0) + 8.0;
    gs_effect_t *solid = obs_get_base_effect(OBS_EFFECT_SOLID);
    if (!solid)
        return;
    gs_eparam_t *colorParam = gs_effect_get_param_by_name(solid, "color");
    if (!colorParam)
        return;

    struct vec4 color;
    vec4_from_rgba(&color, c->guideColor);
    gs_effect_set_vec4(colorParam, &color);

    while (gs_effect_loop(solid, "Solid")) {
        gs_render_start(true);
        for (int i = 0; i < 4; ++i) {
            const Point p0 = q[i];
            const Point p1 = q[(i + 1) % 4];
            if (!std::isfinite(p0.x) || !std::isfinite(p0.y) ||
                !std::isfinite(p1.x) || !std::isfinite(p1.y))
                continue;

            PinFXPoint a{}, b{};
            if (!pinfx_intersect_canvas_line(p0.x * width, p0.y * height,
                                             p1.x * width, p1.y * height,
                                             (double)width, (double)height, a, b))
                continue;

            const double dx = b.x - a.x;
            const double dy = b.y - a.y;
            const double len = std::hypot(dx, dy);
            if (len < 0.001)
                continue;
            const double nx = -dy / len * thickness * 0.5;
            const double ny =  dx / len * thickness * 0.5;
            const PinFXPoint v0{a.x + nx, a.y + ny};
            const PinFXPoint v1{b.x + nx, b.y + ny};
            const PinFXPoint v2{b.x - nx, b.y - ny};
            const PinFXPoint v3{a.x - nx, a.y - ny};
            gs_vertex2f((float)v0.x, (float)v0.y);
            gs_vertex2f((float)v1.x, (float)v1.y);
            gs_vertex2f((float)v2.x, (float)v2.y);
            gs_vertex2f((float)v0.x, (float)v0.y);
            gs_vertex2f((float)v2.x, (float)v2.y);
            gs_vertex2f((float)v3.x, (float)v3.y);
        }
        gs_render_stop(GS_TRIS);
    }
}


void pinfx_draw_frame(PinFXFilter *c, uint32_t w, uint32_t h)
{
    const enum gs_color_space currentSpace = gs_get_color_space();
    float multiplier;
    const char *technique =
        pinfx_get_tech_name_and_multiplier(currentSpace, c->space, &multiplier);
    gs_effect_t *effect = obs_get_base_effect(OBS_EFFECT_DEFAULT);
    gs_texture_t *sourceTex = gs_texrender_get_texture(c->render);
    if (!sourceTex)
        return;

    // 4x supersampling: rasterize the warped mesh at four times the
    // output width and height, then downsample with OBS' linear sampler.
    // This gives the edge coverage substantially more subpixel samples.
    // Perspective guides are drawn into this same 4x target, so the final
    // linear downsample antialiases their edges together with the transformed image.
    constexpr uint32_t aaScale = 4;
    const uint32_t aaWidth = w * aaScale;
    const uint32_t aaHeight = h * aaScale;
    const enum gs_color_format aaFormat = gs_get_format_from_space(currentSpace);
    if (!c->antialiasRender ||
        gs_texrender_get_format(c->antialiasRender) != aaFormat) {
        if (c->antialiasRender)
            gs_texrender_destroy(c->antialiasRender);
        c->antialiasRender = gs_texrender_create(aaFormat, GS_ZS_NONE);
    } else {
        gs_texrender_reset(c->antialiasRender);
    }

    double homography[8];
    const bool validHomography = solveHomography(c->corners, homography);
    constexpr int subdivisions = 32;

    if (c->antialiasRender &&
        gs_texrender_begin_with_color_space(c->antialiasRender, aaWidth, aaHeight,
                                             currentSpace)) {
        gs_viewport_push();
        gs_projection_push();
        gs_matrix_push();
        gs_set_viewport(0, 0, (int)aaWidth, (int)aaHeight);
        gs_ortho(0.0f, (float)aaWidth, 0.0f, (float)aaHeight, -100.0f, 100.0f);

        struct vec4 clearColor;
        vec4_zero(&clearColor);
        gs_clear(GS_CLEAR_COLOR, &clearColor, 0.0f, 0);

        const bool previousSrgb = gs_framebuffer_srgb_enabled();
        gs_blend_state_push();
        gs_blend_function_separate(GS_BLEND_ONE, GS_BLEND_INVSRCALPHA,
                                   GS_BLEND_ONE, GS_BLEND_INVSRCALPHA);
        gs_enable_framebuffer_srgb(true);
        gs_effect_set_texture_srgb(gs_effect_get_param_by_name(effect, "image"), sourceTex);
        gs_effect_set_float(gs_effect_get_param_by_name(effect, "multiplier"), multiplier);

        while (gs_effect_loop(effect, technique)) {
            if (!validHomography) {
                gs_draw_sprite(sourceTex, 0, aaWidth, aaHeight);
                continue;
            }

            gs_render_start(true);
            const auto emitVertex = [c](double u, double v, const Point &p,
                                       uint32_t width, uint32_t height) {
                gs_color(0xFFFFFFFF);
                const double texU=c->mirrorHorizontal ? 1.0-u : u;
                const double texV=c->mirrorVertical ? 1.0-v : v;
                gs_texcoord((float)texU, (float)texV, 0);
                gs_vertex2f((float)(p.x * width), (float)(p.y * height));
            };
            for (int y = 0; y < subdivisions; ++y) {
                const double v0 = (double)y / subdivisions;
                const double v1 = (double)(y + 1) / subdivisions;
                for (int x = 0; x < subdivisions; ++x) {
                    const double u0 = (double)x / subdivisions;
                    const double u1 = (double)(x + 1) / subdivisions;
                    const Point p00 = mapPoint(homography, u0, v0);
                    const Point p10 = mapPoint(homography, u1, v0);
                    const Point p11 = mapPoint(homography, u1, v1);
                    const Point p01 = mapPoint(homography, u0, v1);

                    emitVertex(u0, v0, p00, aaWidth, aaHeight);
                    emitVertex(u1, v0, p10, aaWidth, aaHeight);
                    emitVertex(u1, v1, p11, aaWidth, aaHeight);

                    emitVertex(u0, v0, p00, aaWidth, aaHeight);
                    emitVertex(u1, v1, p11, aaWidth, aaHeight);
                    emitVertex(u0, v1, p01, aaWidth, aaHeight);
                }
            }
            gs_render_stop(GS_TRIS);
        }

        // Exact Cyan-guide draw call from f712bce: after the warped mesh,
        // inside the same 4x antialias render target.
        if (c->filterSource) {
            obs_data_t *guideSettings = obs_source_get_settings(c->filterSource);
            const bool showGuides = obs_data_get_bool(guideSettings, "show_guides");
            obs_data_release(guideSettings);
            if (showGuides) {
                gs_blend_state_push();
                gs_blend_function(GS_BLEND_SRCALPHA, GS_BLEND_INVSRCALPHA);
                pinfx_draw_extended_guides(c, aaWidth, aaHeight);
                gs_blend_state_pop();
            }
        }

        gs_blend_state_pop();
        gs_matrix_pop();
        gs_projection_pop();
        gs_viewport_pop();
        gs_texrender_end(c->antialiasRender);
        gs_enable_framebuffer_srgb(previousSrgb);

        gs_texture_t *aaTexture = gs_texrender_get_texture(c->antialiasRender);
        if (aaTexture) {
            const bool outputPreviousSrgb = gs_framebuffer_srgb_enabled();
            gs_enable_framebuffer_srgb(true);
            gs_eparam_t *aaImageParam = gs_effect_get_param_by_name(effect, "image");
            gs_effect_set_texture_srgb(aaImageParam, aaTexture);
            gs_effect_set_float(gs_effect_get_param_by_name(effect, "multiplier"), 1.0f);
            gs_sampler_info aaSamplerInfo{};
            aaSamplerInfo.filter = GS_FILTER_LINEAR;
            aaSamplerInfo.address_u = GS_ADDRESS_CLAMP;
            aaSamplerInfo.address_v = GS_ADDRESS_CLAMP;
            gs_samplerstate_t *aaSampler = gs_samplerstate_create(&aaSamplerInfo);
            if (aaSampler)
                gs_effect_set_next_sampler(aaImageParam, aaSampler);
            gs_blend_state_push();
            gs_blend_function_separate(GS_BLEND_ONE, GS_BLEND_INVSRCALPHA,
                                       GS_BLEND_ONE, GS_BLEND_INVSRCALPHA);
            while (gs_effect_loop(effect, "Draw"))
                gs_draw_sprite(aaTexture, 0, w, h);
            gs_blend_state_pop();
            if (aaSampler)
                gs_samplerstate_destroy(aaSampler);
            gs_enable_framebuffer_srgb(outputPreviousSrgb);
        }
        return;
    }

    // Allocation/size failure: preserve the un-antialiased render rather than
    // dropping the transformed source.
    const bool previousSrgb = gs_framebuffer_srgb_enabled();
    gs_enable_framebuffer_srgb(true);
    gs_effect_set_texture_srgb(gs_effect_get_param_by_name(effect, "image"), sourceTex);
    gs_effect_set_float(gs_effect_get_param_by_name(effect, "multiplier"), multiplier);
    gs_blend_state_push();
    gs_blend_function_separate(GS_BLEND_ONE, GS_BLEND_INVSRCALPHA,
                               GS_BLEND_ONE, GS_BLEND_INVSRCALPHA);
    while (gs_effect_loop(effect, technique)) {
        if (!validHomography) {
            gs_draw_sprite(sourceTex, 0, w, h);
            continue;
        }
        gs_render_start(true);
        for (int y = 0; y < subdivisions; ++y) {
            const double v0 = (double)y / subdivisions;
            const double v1 = (double)(y + 1) / subdivisions;
            for (int x = 0; x < subdivisions; ++x) {
                const double u0 = (double)x / subdivisions;
                const double u1 = (double)(x + 1) / subdivisions;
                const Point p00 = mapPoint(homography, u0, v0);
                const Point p10 = mapPoint(homography, u1, v0);
                const Point p11 = mapPoint(homography, u1, v1);
                const Point p01 = mapPoint(homography, u0, v1);
                const auto emitVertex = [c](double u, double v, const Point &p, uint32_t width, uint32_t height) {
                    gs_color(0xFFFFFFFF);
                    const double texU=c->mirrorHorizontal ? 1.0-u : u;
                    const double texV=c->mirrorVertical ? 1.0-v : v;
                    gs_texcoord((float)texU, (float)texV, 0);
                    gs_vertex2f((float)(p.x * width), (float)(p.y * height));
                };
                emitVertex(u0,v0,p00,w,h); emitVertex(u1,v0,p10,w,h); emitVertex(u1,v1,p11,w,h);
                emitVertex(u0,v0,p00,w,h); emitVertex(u1,v1,p11,w,h); emitVertex(u0,v1,p01,w,h);
            }
        }
        gs_render_stop(GS_TRIS);
    }
    gs_enable_framebuffer_srgb(previousSrgb);
    gs_blend_state_pop();
}

// Direct port of Exeldro's effect_3d_video_render(): identity transform only.
void pinfx_filter_video_render(void *data, gs_effect_t *eff)
{
    UNUSED_PARAMETER(eff);
    auto *c = static_cast<PinFXFilter *>(data);
    obs_source_t *target = obs_filter_get_target(c->filterSource);
    obs_source_t *parent = obs_filter_get_parent(c->filterSource);
    const uint32_t baseWidth = obs_source_get_base_width(target);
    const uint32_t baseHeight = obs_source_get_base_height(target);
    if (!baseWidth || !baseHeight || !target || !parent) {
        obs_source_skip_video_filter(c->filterSource);
        return;
    }
    if (c->processedFrame) {
        pinfx_draw_frame(c, baseWidth, baseHeight);
        return;
    }

    const enum gs_color_space preferredSpaces[] = {
        GS_CS_SRGB, GS_CS_SRGB_16F, GS_CS_709_EXTENDED,
    };
    const enum gs_color_space space =
        obs_source_get_color_space(target, OBS_COUNTOF(preferredSpaces), preferredSpaces);
    const enum gs_color_format format = gs_get_format_from_space(space);
    if (!c->render || gs_texrender_get_format(c->render) != format) {
        if (c->render)
            gs_texrender_destroy(c->render);
        c->render = gs_texrender_create(format, GS_ZS_NONE);
    } else {
        gs_texrender_reset(c->render);
    }

    if (c->render &&
        gs_texrender_begin_with_color_space(c->render, baseWidth, baseHeight, space)) {
        gs_viewport_push();
        gs_matrix_push();
        gs_blend_state_push();
        gs_reset_blend_state();
        gs_enable_blending(false);
        gs_blend_function(GS_BLEND_ONE, GS_BLEND_ZERO);

        const float w = (float)baseWidth;
        const float h = (float)baseHeight;
        struct vec4 clearColor;
        const uint32_t parentFlags = obs_source_get_output_flags(target);
        const bool customDraw = (parentFlags & OBS_SOURCE_CUSTOM_DRAW) != 0;
        const bool async = (parentFlags & OBS_SOURCE_ASYNC) != 0;
        vec4_zero(&clearColor);
        gs_clear(GS_CLEAR_COLOR, &clearColor, 0.0f, 0);

        gs_ortho(-1.0f, 1.0f, -1.0f, 1.0f,
                 -(float)(1 << 22), (float)(1 << 22));

        // Exeldro's orthographic scale operation: scale the source in
        // normalized source space around the canvas center, before mapping
        // source pixels to the [-1,+1] capture texture.
        gs_matrix_scale3f(c->zoom, c->zoom, 1.0f);
        if (std::abs(c->rotation) > 0.0001f) {
            // Aspect-correct rotation in source-pixel space around the
            // source center. Keep the zero-rotation render path unchanged.
            gs_matrix_scale3f(2.0f / w, 2.0f / h, 1.0f);
            gs_matrix_rotaa4f(0.0f, 0.0f, 1.0f,
                              c->rotation * 0.017453292519943295f);
            const float cs = std::cos(c->rotation * 0.017453292519943295f);
            const float sn = std::sin(c->rotation * 0.017453292519943295f);
            const float rotatedWidth = c->zoom *
                (std::abs(cs) * w + std::abs(sn) * h);
            const float rotatedHeight = c->zoom *
                (std::abs(sn) * w + std::abs(cs) * h);
            const float rotationFit = std::min({1.0f,
                w / std::max(rotatedWidth, 1.0f),
                h / std::max(rotatedHeight, 1.0f)});
            gs_matrix_scale3f(w * 0.5f * rotationFit,
                              h * 0.5f * rotationFit, 1.0f);
        }
        gs_matrix_translate3f(-1.0f, -1.0f, 0.0f);
        gs_matrix_scale3f(2.0f / w, 2.0f / h, 1.0f);

        if (target == parent && !customDraw && !async)
            obs_source_default_render(target);
        else
            obs_source_video_render(target);

        gs_blend_state_pop();
        gs_matrix_pop();
        gs_viewport_pop();
        gs_texrender_end(c->render);
        c->space = space;
        c->processedFrame = true;
    }
    pinfx_draw_frame(c, baseWidth, baseHeight);
}

void pinfx_filter_video_tick(void *data, float seconds)
{
    UNUSED_PARAMETER(seconds);
    static_cast<PinFXFilter *>(data)->processedFrame = false;
}
obs_source_info pinfx_filter_info={};
}

void pinfx_invalidate_queued_overlay_updates()
{
    overlayGeneration.fetch_add(1);
}

MODULE_EXPORT const char *obs_module_description(void){return "3D Corner Pin FX - perspective corner pin for OBS Studio";}
bool obs_module_load(void){
    pinfx_filter_info.id="3d_pinfx_filter";pinfx_filter_info.type=OBS_SOURCE_TYPE_FILTER;pinfx_filter_info.output_flags=OBS_SOURCE_VIDEO|OBS_SOURCE_SRGB;
    pinfx_filter_info.get_name=pinfx_filter_name;pinfx_filter_info.create=pinfx_filter_create;pinfx_filter_info.destroy=pinfx_filter_destroy;
    pinfx_filter_info.get_properties=pinfx_filter_properties;pinfx_filter_info.get_defaults=pinfx_filter_defaults;
    pinfx_filter_info.update=pinfx_filter_update;pinfx_filter_info.video_render=pinfx_filter_video_render;pinfx_filter_info.video_tick=pinfx_filter_video_tick;pinfx_filter_info.filter_remove=pinfx_filter_remove;
    obs_register_source(&pinfx_filter_info);blog(LOG_INFO,"[3d-pinfx] Filter registered (build %s)",PLUGIN_BUILD_VERSION);
    previewOverlay=new PinFXPreviewOverlay(QApplication::instance());previewOverlay->start();return true;
}
void obs_module_unload(void){delete previewOverlay;previewOverlay=nullptr;}
