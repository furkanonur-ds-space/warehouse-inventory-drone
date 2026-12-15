/*
 * The three loops of the exploration that Python is too slow for: what the
 * range sensor sees, what that adds to the map, and how far every place is.
 *
 * Grids are row-major bytes, [y * width + x].
 *   map:   0 unknown, 1 free, 2 occupied
 *   truth: 0 free, 1 solid
 */
#include <math.h>
#include <stdlib.h>

/* Walk one ray through the true world in half-cell steps. Returns the range,
 * or max_range when nothing was hit. */
static double cast(const unsigned char *truth, int w, int h, double cell,
                   double x, double y, double angle, double max_range)
{
    const double step = cell * 0.25, dx = cos(angle), dy = sin(angle);
    for (double r = 0; r < max_range; r += step) {
        int i = (int)floor((x + r * dx) / cell);
        int j = (int)floor((y + r * dy) / cell);
        if (i < 0 || j < 0 || i >= w || j >= h) return max_range;
        if (truth[j * w + i]) return r;
    }
    return max_range;
}

void sense(const unsigned char *truth, int w, int h, double cell,
           double x, double y, const double *angles, int n,
           double max_range, double *ranges)
{
    for (int k = 0; k < n; k++)
        ranges[k] = cast(truth, w, h, cell, x, y, angles[k], max_range);
}

/* Put a set of ranges on the map: free up to clear, occupied at the hit.
 *
 * What a cell is goes by the count of both. One reading a centimetre short
 * puts a hit inside the aisle, and in an aisle of 0.50 m a few of those close
 * it for good if a single hit decides. Rays keep passing through such a cell
 * and outvote it, while a cell of a real shelf is hardly ever passed. */
static void mark(unsigned char *map, unsigned short *hits,
                 unsigned short *passes, int c, int hit)
{
    unsigned short *n = hit ? hits + c : passes + c;
    if (*n < 60000) (*n)++;
    map[c] = hits[c] * 4 > passes[c] ? 2 : 1;
}

void integrate(unsigned char *map, unsigned short *hits,
               unsigned short *passes, int w, int h, double cell,
               double x, double y, const double *angles, const double *ranges,
               const double *clear, int n, double max_range)
{
    const double step = cell * 0.5;
    for (int k = 0; k < n; k++) {
        double dx = cos(angles[k]), dy = sin(angles[k]);
        int last = -1;
        double end = fmin(ranges[k] - 0.5 * cell, clear[k]);
        for (double r = 0; r < end; r += step) {
            int i = (int)floor((x + r * dx) / cell);
            int j = (int)floor((y + r * dy) / cell);
            if (i < 0 || j < 0 || i >= w || j >= h) break;
            if (j * w + i != last) mark(map, hits, passes, last = j * w + i, 0);
        }
        if (ranges[k] < max_range - 1e-6) {
            double r = ranges[k] + 0.25 * cell;
            int i = (int)floor((x + r * dx) / cell);
            int j = (int)floor((y + r * dy) / cell);
            if (i >= 0 && j >= 0 && i < w && j < h)
                mark(map, hits, passes, j * w + i, 1);
        }
    }
}

/* Dijkstra over the cells marked in open, eight neighbours. A step costs its
 * length times the cost of the cell it enters, which is how a path is kept off
 * the racks where there is room. dist is the length in metres of the cheapest
 * path and negative where there is no way; from holds the cell each was
 * reached from. Returns 0, or -1 without memory. */
typedef struct { float d; int c; } node;

int distances(const unsigned char *open, const float *cost, int w, int h,
              double cell, int start, float *dist, int *from)
{
    static const int di[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static const int dj[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    size_t cap = (size_t)w * h * 8 + 8, size = 0;
    node *heap = malloc(cap * sizeof *heap);
    if (!heap) return -1;
    for (int c = 0; c < w * h; c++) { dist[c] = -1.0f; from[c] = -1; }
    float *best = malloc(sizeof(float) * (size_t)w * h);
    if (!best) { free(heap); return -1; }
    for (int c = 0; c < w * h; c++) best[c] = 1e30f;
    best[start] = 0;
    unsigned char *done = calloc((size_t)w * h, 1);
    if (!done) { free(heap); free(best); return -1; }
    dist[start] = 0;
    heap[size++] = (node){0, start};
    while (size) {
        node top = heap[0], last = heap[--size];
        size_t p = 0;
        for (;;) {
            size_t q = 2 * p + 1;
            if (q >= size) break;
            if (q + 1 < size && heap[q + 1].d < heap[q].d) q++;
            if (heap[q].d >= last.d) break;
            heap[p] = heap[q];
            p = q;
        }
        if (size) heap[p] = last;
        if (done[top.c]) continue;
        done[top.c] = 1;
        int i = top.c % w, j = top.c / w;
        for (int k = 0; k < 8; k++) {
            int a = i + di[k], b = j + dj[k];
            if (a < 0 || b < 0 || a >= w || b >= h) continue;
            int c = b * w + a;
            if (!open[c] || done[c]) continue;
            float step = (float)(cell * (k < 4 ? 1.0 : 1.41421356));
            float d = top.d + step * cost[c];
            if (d >= best[c]) continue;
            dist[c] = dist[top.c] + step;
            best[c] = d;
            from[c] = top.c;
            size_t s = size++;
            while (s && heap[(s - 1) / 2].d > d) {
                heap[s] = heap[(s - 1) / 2];
                s = (s - 1) / 2;
            }
            heap[s] = (node){d, c};
        }
    }
    free(best);
    free(done);
    free(heap);
    return 0;
}
