/*
 * Link-only stand-ins for DJI's libduml_hal.so and libduml_fb.so, so g3ar and g3ar_probe can be built
 * where DJI's libraries are not available (CI). Build this file twice, once per library, with the
 * library's soname:
 *
 *   cc -shared -fPIC -DSTUB_HAL -Wl,-soname,libduml_hal.so -o libduml_hal.so hal_stubs.c
 *   cc -shared -fPIC -DSTUB_FB  -Wl,-soname,libduml_fb.so  -o libduml_fb.so  hal_stubs.c
 *
 * Only the sonames and symbol names end up in the binaries that link against these, so those binaries
 * load DJI's real libraries from /system/lib64 on the goggles. Never copy these stubs to the goggles.
 * Every function here fails: none of them is ever meant to run.
 */
#include <stddef.h>

#include "../src/g3hal.h"

#define FAIL (-1)

#ifdef STUB_HAL
duss_result_t duss_hal_initialize(duss_hal_device_desc_t *t) { (void)t; return FAIL; }
duss_result_t duss_hal_deinitialize(void) { return FAIL; }
duss_result_t duss_hal_attach_disp(char *n, duss_hal_obj_handle_t *o) { (void)n; (void)o; return FAIL; }
duss_result_t duss_hal_detach_disp(duss_hal_obj_handle_t o) { (void)o; return FAIL; }
duss_result_t duss_hal_attach_ion_mem(char *n, duss_hal_obj_handle_t *o) { (void)n; (void)o; return FAIL; }
duss_result_t duss_hal_detach_ion_mem(duss_hal_obj_handle_t o) { (void)o; return FAIL; }
duss_result_t duss_hal_device_open(const char *n, void *u, duss_hal_obj_handle_t *o) { (void)n; (void)u; (void)o; return FAIL; }
duss_result_t duss_hal_device_close(duss_hal_obj_handle_t o) { (void)o; return FAIL; }
duss_result_t duss_hal_display_open(duss_hal_obj_handle_t d, duss_disp_instance_handle_t **o, uint8_t v) { (void)d; (void)o; (void)v; return FAIL; }
duss_result_t duss_hal_display_close(duss_disp_instance_handle_t *d) { (void)d; return FAIL; }
duss_result_t duss_hal_display_aquire_plane(duss_disp_instance_handle_t *d, uint8_t t, int8_t *p) { (void)d; (void)t; (void)p; return FAIL; }
duss_result_t duss_hal_display_release_plane(duss_disp_instance_handle_t *d, int8_t p) { (void)d; (void)p; return FAIL; }
duss_result_t duss_hal_display_plane_blending_set(duss_disp_instance_handle_t *d, int8_t p, duss_disp_plane_blending_t *b) { (void)d; (void)p; (void)b; return FAIL; }
duss_result_t duss_hal_display_port_enable(duss_disp_instance_handle_t *d, uint8_t p, uint8_t e) { (void)d; (void)p; (void)e; return FAIL; }
duss_result_t duss_hal_display_push_frame(duss_disp_instance_handle_t *d, int8_t p, void *fb) { (void)d; (void)p; (void)fb; return FAIL; }
duss_result_t duss_hal_mem_sync(duss_hal_mem_handle_t m, uint32_t dir) { (void)m; (void)dir; return FAIL; }
#endif

#ifdef STUB_FB
duss_result_t fb_mem_init(void) { return FAIL; }
duss_result_t fb_mem_deinit(void) { return FAIL; }
void *fb_mem_alloc_with_info(duss_hal_obj_handle_t ion, int32_t w, int32_t h, int32_t f, int32_t a, int32_t c,
                             int32_t fl, void *fb) {
    (void)ion; (void)w; (void)h; (void)f; (void)a; (void)c; (void)fl; (void)fb;
    return NULL;
}
duss_result_t fb_mem_free(void *fb) { (void)fb; return FAIL; }
#endif
