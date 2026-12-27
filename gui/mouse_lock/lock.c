/* Holds the mouse pointer in place and reports how it would have moved, the way games do
 * on Wayland. Qt offers neither, so this talks to the desktop over Qt's own connection:
 * Qt reads it, and the functions below are then called on the app's main thread. */
#include <string.h>
#include <wayland-client.h>
#include "constraints.h"
#include "relative.h"

typedef void (*moved_fn)(double right, double down);

static struct zwp_pointer_constraints_v1 *constraints;
static struct zwp_relative_pointer_manager_v1 *relatives;
static struct wl_pointer *pointer;
static struct wl_surface *under;                 /* the window the pointer is in */
static struct zwp_locked_pointer_v1 *locked;
static struct zwp_relative_pointer_v1 *relative;
static moved_fn moved;

static void found(void *d, struct wl_registry *registry, uint32_t name, const char *what, uint32_t version) {
    if (!strcmp(what, zwp_pointer_constraints_v1_interface.name))
        constraints = wl_registry_bind(registry, name, &zwp_pointer_constraints_v1_interface, 1);
    else if (!strcmp(what, zwp_relative_pointer_manager_v1_interface.name))
        relatives = wl_registry_bind(registry, name, &zwp_relative_pointer_manager_v1_interface, 1);
}
static void lost(void *d, struct wl_registry *r, uint32_t name) {}
static const struct wl_registry_listener registry_events = {found, lost};

static void enter(void *d, struct wl_pointer *p, uint32_t serial, struct wl_surface *s, wl_fixed_t x, wl_fixed_t y) { under = s; }
static void leave(void *d, struct wl_pointer *p, uint32_t serial, struct wl_surface *s) { if (under == s) under = NULL; }
static void motion(void *d, struct wl_pointer *p, uint32_t t, wl_fixed_t x, wl_fixed_t y) {}
static void button(void *d, struct wl_pointer *p, uint32_t s, uint32_t t, uint32_t b, uint32_t state) {}
static void axis(void *d, struct wl_pointer *p, uint32_t t, uint32_t a, wl_fixed_t v) {}
static void frame(void *d, struct wl_pointer *p) {}
static void axis_source(void *d, struct wl_pointer *p, uint32_t s) {}
static void axis_stop(void *d, struct wl_pointer *p, uint32_t t, uint32_t a) {}
static void axis_discrete(void *d, struct wl_pointer *p, uint32_t a, int32_t n) {}
static void axis_value120(void *d, struct wl_pointer *p, uint32_t a, int32_t n) {}
static void axis_direction(void *d, struct wl_pointer *p, uint32_t a, uint32_t way) {}
static const struct wl_pointer_listener pointer_events = {
    .enter = enter, .leave = leave, .motion = motion, .button = button, .axis = axis, .frame = frame,
    .axis_source = axis_source, .axis_stop = axis_stop, .axis_discrete = axis_discrete,
    .axis_value120 = axis_value120, .axis_relative_direction = axis_direction,
};

static void moves(void *d, struct zwp_relative_pointer_v1 *r, uint32_t high, uint32_t low,
                  wl_fixed_t x, wl_fixed_t y, wl_fixed_t raw_x, wl_fixed_t raw_y) {
    if (locked) moved(wl_fixed_to_double(x), wl_fixed_to_double(y));
}
static const struct zwp_relative_pointer_v1_listener relative_events = {moves};
static void began(void *d, struct zwp_locked_pointer_v1 *l) {}
static void ended(void *d, struct zwp_locked_pointer_v1 *l) {}
static const struct zwp_locked_pointer_v1_listener locked_events = {began, ended};

/* 1 when this desktop can do it */
int mouse_lock_start(struct wl_display *display, struct wl_seat *seat, moved_fn report) {
    if (!display || !seat) return 0;
    moved = report;
    struct wl_event_queue *queue = wl_display_create_queue(display);   /* leaves Qt's alone */
    struct wl_display *ours = wl_proxy_create_wrapper(display);
    wl_proxy_set_queue((struct wl_proxy *)ours, queue);
    struct wl_registry *registry = wl_display_get_registry(ours);
    wl_proxy_wrapper_destroy(ours);
    wl_registry_add_listener(registry, &registry_events, NULL);
    wl_display_roundtrip_queue(display, queue);
    wl_registry_destroy(registry);
    if (constraints) wl_proxy_set_queue((struct wl_proxy *)constraints, NULL);
    if (relatives) wl_proxy_set_queue((struct wl_proxy *)relatives, NULL);
    wl_event_queue_destroy(queue);
    if (!constraints || !relatives) return 0;
    struct wl_seat *wrapped = wl_proxy_create_wrapper(seat);
    wl_proxy_set_queue((struct wl_proxy *)wrapped, NULL);
    pointer = wl_seat_get_pointer(wrapped);
    wl_proxy_wrapper_destroy(wrapped);
    wl_pointer_add_listener(pointer, &pointer_events, NULL);
    wl_display_flush(display);
    return 1;
}

void mouse_lock_off(struct wl_display *display) {
    if (relative) zwp_relative_pointer_v1_destroy(relative);
    if (locked) zwp_locked_pointer_v1_destroy(locked);
    relative = NULL;
    locked = NULL;
    wl_display_flush(display);
}

int mouse_lock_on(struct wl_display *display) {
    if (!pointer || !under) return 0;
    if (locked) return 1;
    locked = zwp_pointer_constraints_v1_lock_pointer(constraints, under, pointer, NULL,
                                                     ZWP_POINTER_CONSTRAINTS_V1_LIFETIME_PERSISTENT);
    zwp_locked_pointer_v1_add_listener(locked, &locked_events, NULL);
    relative = zwp_relative_pointer_manager_v1_get_relative_pointer(relatives, pointer);
    zwp_relative_pointer_v1_add_listener(relative, &relative_events, NULL);
    wl_display_flush(display);
    return 1;
}
