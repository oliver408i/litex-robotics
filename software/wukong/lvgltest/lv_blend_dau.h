/* LVGL software-blend hooks -> DAU (gateware/dau.py), via
 * LV_USE_DRAW_SW_ASM = LV_DRAW_SW_ASM_CUSTOM. Included by LVGL's blend sources.
 *
 * XRGB8888 destinations go through LVGL's RGB888 blend code with dest_px_size 4, so
 * these are the *_TO_RGB888 hooks. Each returns LV_RESULT_OK when the DAU did the
 * work, LV_RESULT_INVALID to fall back to the software loop (wrong pixel size, area
 * below the size threshold, address outside DDR3, DAU disabled). */
#ifndef LV_BLEND_DAU_H
#define LV_BLEND_DAU_H

#include <stdint.h>

struct _lv_draw_sw_blend_fill_dsc_t;
struct _lv_draw_sw_blend_image_dsc_t;

/* variant: 0 plain, 1 with opa, 2 with mask, 3 mask + opa */
int lv_dau_fill(struct _lv_draw_sw_blend_fill_dsc_t * dsc, uint32_t dest_px_size, int variant);
/* variant: 0 XRGB copy, 1 XRGB with opa, 2 ARGB normal, 3 ARGB with opa */
int lv_dau_image(struct _lv_draw_sw_blend_image_dsc_t * dsc, uint32_t dest_px_size,
                 uint32_t src_px_size, int variant);

#define LV_DRAW_SW_COLOR_BLEND_TO_RGB888(dsc, dpx)                 lv_dau_fill(dsc, dpx, 0)
#define LV_DRAW_SW_COLOR_BLEND_TO_RGB888_WITH_OPA(dsc, dpx)        lv_dau_fill(dsc, dpx, 1)
#define LV_DRAW_SW_COLOR_BLEND_TO_RGB888_WITH_MASK(dsc, dpx)       lv_dau_fill(dsc, dpx, 2)
#define LV_DRAW_SW_COLOR_BLEND_TO_RGB888_MIX_MASK_OPA(dsc, dpx)    lv_dau_fill(dsc, dpx, 3)

#define LV_DRAW_SW_RGB888_BLEND_NORMAL_TO_RGB888(dsc, dpx, spx)          lv_dau_image(dsc, dpx, spx, 0)
#define LV_DRAW_SW_RGB888_BLEND_NORMAL_TO_RGB888_WITH_OPA(dsc, dpx, spx) lv_dau_image(dsc, dpx, spx, 1)
#define LV_DRAW_SW_ARGB8888_BLEND_NORMAL_TO_RGB888(dsc, dpx)             lv_dau_image(dsc, dpx, 4, 2)
#define LV_DRAW_SW_ARGB8888_BLEND_NORMAL_TO_RGB888_WITH_OPA(dsc, dpx)    lv_dau_image(dsc, dpx, 4, 3)

#endif
