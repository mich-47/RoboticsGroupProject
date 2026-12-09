#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <vector>

namespace sim {

enum : unsigned char { CELL_FREE = 0, CELL_SOLID = 1, CELL_DANGER = 2 };

struct Rgb { int r, g, b; };

inline Rgb pixel_rgb(const unsigned char* bgra, int stride, int x, int y) {
    const unsigned char* p = bgra + (size_t)y * (size_t)stride + 4 * (size_t)x;
    return Rgb{p[2], p[1], p[0]};
}

inline void classify_outdoor(const unsigned char* bgra, int w, int h, int stride,
                             int greenMargin, std::vector<unsigned char>& mask) {
    mask.assign((size_t)w * h, CELL_FREE);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            Rgb c = pixel_rgb(bgra, stride, x, y);
            if (c.g >= c.r + greenMargin && c.g >= c.b + greenMargin)
                mask[(size_t)y * w + x] = CELL_SOLID;
        }
}


template <typename Pred>
inline void mark_big_groups(int w, int h, Pred inSet, int minArea,
                            std::vector<unsigned char>& mask, unsigned char value) {
    std::vector<unsigned char> seen((size_t)w * h, 0);
    std::vector<int> stack, group;
    for (int sy = 0; sy < h; ++sy)
        for (int sx = 0; sx < w; ++sx) {
            size_t s = (size_t)sy * w + sx;
            if (seen[s] || !inSet(sx, sy)) continue;
            group.clear();
            stack.clear();
            seen[s] = 1;
            stack.push_back((int)s);
            while (!stack.empty()) {
                int i = stack.back();
                stack.pop_back();
                group.push_back(i);
                int x = i % w, y = i / w;
                const int nx[4] = {x + 1, x - 1, x, x};
                const int ny[4] = {y, y, y + 1, y - 1};
                for (int k = 0; k < 4; ++k) {
                    if (nx[k] < 0 || ny[k] < 0 || nx[k] >= w || ny[k] >= h) continue;
                    size_t j = (size_t)ny[k] * w + nx[k];
                    if (seen[j] || !inSet(nx[k], ny[k])) continue;
                    seen[j] = 1;
                    stack.push_back((int)j);
                }
            }
            if ((int)group.size() >= minArea)
                for (int i : group) mask[(size_t)i] = value;
        }
}


// ---------------------------------------------------------------------------
// Indoor floor plans (doors version)
//
// Colours used by the plans:
//   light ivory  (250,247,239)  corridors / open space. Also the thin wall lines
//                               that separate neighbouring rooms.
//   dark cream   (232,229,221)  rooms
//   darker tan   (190,185,171)  service / unlabelled rooms
//   blue         (197,218,222)  toilets            -> treated as rooms
//   purple       (220,198,229)  lifts, pods, stairs -> treated as open space
//                               (stairs are made deadly by the "stairs" lines in the .txt)
//   red          (237, 28, 36)  doors
//   pure white   (255,255,255)  holes (atriums)     -> deadly
//
// Rules:
//   * the robot moves freely in open space,
//   * the robot may enter a room ONLY through a red door,
//   * thin ivory wall lines between rooms are solid,
//   * holes are deadly, as before.
// ---------------------------------------------------------------------------
enum : unsigned char { K_NONE = 0, K_OPEN = 1, K_ROOM = 2, K_DOOR = 3, K_OTHER = 4, K_WALL = 5 };

// Tunables (in picture pixels).
const int WALL_OPEN_RADIUS = 3;   // ivory lines up to ~2*radius px thick count as walls
const int ROOM_EDGE_PX     = 2;   // thickness of the invisible wall between a room and open space
const int WALL_GROW_PX     = 1;   // extra thickness on every wall, stops fast robots tunnelling

inline int colour_dist2(Rgb c, int r, int g, int b) {
    int dr = c.r - r, dg = c.g - g, db = c.b - b;
    return dr * dr + dg * dg + db * db;
}

// Square erosion (or dilation) of a binary image by `rad`, done in two 1-D passes.
inline void morph_square(std::vector<unsigned char>& img, int w, int h, int rad, bool erode) {
    const unsigned char fillVal = erode ? 1 : 0;   // value assumed outside the image
    std::vector<unsigned char> tmp(img.size());
    for (int pass = 0; pass < 2; ++pass) {
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x) {
                unsigned char acc = erode ? 1 : 0;
                for (int k = -rad; k <= rad; ++k) {
                    int xx = pass == 0 ? x + k : x;
                    int yy = pass == 0 ? y : y + k;
                    unsigned char v = (xx < 0 || yy < 0 || xx >= w || yy >= h)
                                          ? fillVal : img[(size_t)yy * w + xx];
                    if (erode) acc &= v; else acc |= v;
                }
                tmp[(size_t)y * w + x] = acc;
            }
        img.swap(tmp);
    }
}

inline void classify_indoor(const unsigned char* bgra, int w, int h, int stride,
                            std::vector<unsigned char>& mask) {
    const int HOLE_MIN_AREA = 300;
    const size_t N = (size_t)w * h;
    mask.assign(N, CELL_FREE);

    // ---- 1. outside of the building (neutral grey/white reachable from the picture edge)
    auto neutral = [&](int x, int y) {
        Rgb c = pixel_rgb(bgra, stride, x, y);
        int hi = std::max(c.r, std::max(c.g, c.b));
        int lo = std::min(c.r, std::min(c.g, c.b));
        return hi - lo <= 4;
    };
    std::vector<unsigned char> outside(N, 0);
    std::vector<int> stack;
    auto push = [&](int x, int y) {
        if (x < 0 || y < 0 || x >= w || y >= h) return;
        size_t i = (size_t)y * w + x;
        if (outside[i] || !neutral(x, y)) return;
        outside[i] = 1;
        stack.push_back((int)i);
    };
    for (int x = 0; x < w; ++x) { push(x, 0); push(x, h - 1); }
    for (int y = 0; y < h; ++y) { push(0, y); push(w - 1, y); }
    while (!stack.empty()) {
        int i = stack.back();
        stack.pop_back();
        int x = i % w, y = i / w;
        push(x + 1, y); push(x - 1, y); push(x, y + 1); push(x, y - 1);
    }
    for (size_t i = 0; i < N; ++i)
        if (outside[i]) mask[i] = CELL_SOLID;

    // ---- 2. holes (pure white inside the building) are deadly
    mark_big_groups(w, h, [&](int x, int y) {
        if (outside[(size_t)y * w + x]) return false;
        Rgb c = pixel_rgb(bgra, stride, x, y);
        return std::min(c.r, std::min(c.g, c.b)) >= 254;
    }, HOLE_MIN_AREA, mask, CELL_DANGER);

    // ---- 3. classify every remaining pixel by colour
    struct Pal { int r, g, b; unsigned char kind; int maxD2; };
    // Open space is matched tightly: pale anti-aliasing around text must not count as
    // "thin ivory wall". Everything that matches nothing is resolved in step 4.
    static const Pal pal[] = {
        {250, 247, 239, K_OPEN, 3 * 3},    // corridor
        {220, 198, 229, K_OPEN, 8 * 8},    // lifts, pods, stairs
        {232, 229, 221, K_ROOM, 6 * 6},    // rooms
        {190, 185, 171, K_ROOM, 6 * 6},    // darker rooms
        {197, 218, 222, K_ROOM, 8 * 8},    // toilets
    };
    std::vector<unsigned char> cls(N, K_NONE);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            size_t i = (size_t)y * w + x;
            if (mask[i] != CELL_FREE) continue;
            Rgb c = pixel_rgb(bgra, stride, x, y);
            if (c.r >= 200 && c.g <= 90 && c.b <= 90) { cls[i] = K_DOOR; continue; }
            // saturated blue = the highlight outline drawn round a selected room: a wall
            if (c.b >= 200 && c.r <= 160 && c.b - c.r >= 80) { cls[i] = K_WALL; continue; }
            unsigned char kind = K_OTHER;
            for (const Pal& p : pal)
                if (colour_dist2(c, p.r, p.g, p.b) <= p.maxD2) { kind = p.kind; break; }
            cls[i] = kind;
        }

    // ---- 4. text, icons and anti-aliased pixels take the class of their nearest
    //         classified neighbour (so a label inside a room stays part of the room)
    {
        std::vector<int> queue;
        queue.reserve(N);
        for (size_t i = 0; i < N; ++i)
            if (cls[i] != K_NONE && cls[i] != K_OTHER && cls[i] != K_WALL) queue.push_back((int)i);
        for (size_t head = 0; head < queue.size(); ++head) {
            int i = queue[head];
            int x = i % w, y = i / w;
            const int nx[4] = {x + 1, x - 1, x, x};
            const int ny[4] = {y, y, y + 1, y - 1};
            for (int k = 0; k < 4; ++k) {
                if (nx[k] < 0 || ny[k] < 0 || nx[k] >= w || ny[k] >= h) continue;
                size_t j = (size_t)ny[k] * w + nx[k];
                if (cls[j] != K_OTHER) continue;
                cls[j] = cls[(size_t)i] == K_DOOR ? K_OPEN : cls[(size_t)i];
                queue.push_back((int)j);
            }
        }
    }

    // ---- 5. thin ivory lines are walls: keep only the "thick" open space
    std::vector<unsigned char> openCore(N, 0);
    for (size_t i = 0; i < N; ++i) openCore[i] = (cls[i] == K_OPEN) ? 1 : 0;
    morph_square(openCore, w, h, WALL_OPEN_RADIUS, true);    // erode
    morph_square(openCore, w, h, WALL_OPEN_RADIUS, false);   // dilate  => opening

    std::vector<unsigned char> wall(N, 0);
    for (size_t i = 0; i < N; ++i)
        if ((cls[i] == K_OPEN && !openCore[i]) || cls[i] == K_WALL) wall[i] = 1;

    // ---- 6. rooms touching open space directly get an invisible wall, except at doors
    std::vector<unsigned char> edge = openCore;
    for (int k = 0; k < ROOM_EDGE_PX; ++k) morph_square(edge, w, h, 1, false);
    for (size_t i = 0; i < N; ++i)
        if (cls[i] == K_ROOM && edge[i]) wall[i] = 1;

    // ---- 7. make walls a little thicker (never over a door)
    std::vector<unsigned char> thick = wall;
    for (int k = 0; k < WALL_GROW_PX; ++k) morph_square(thick, w, h, 1, false);

    for (size_t i = 0; i < N; ++i) {
        if (mask[i] != CELL_FREE) continue;          // outside / hole already decided
        if (cls[i] == K_DOOR) continue;              // doors are always passable
        if (cls[i] == K_NONE || thick[i]) mask[i] = CELL_SOLID;
    }
}

}  // namespace sim
