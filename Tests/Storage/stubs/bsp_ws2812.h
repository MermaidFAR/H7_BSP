#pragma once
struct Struct_WS2812_Color {};
inline constexpr Struct_WS2812_Color WS2812_COLOR_BLACK{}, WS2812_COLOR_RED{}, WS2812_COLOR_YELLOW{},
    WS2812_COLOR_BLUE{}, WS2812_COLOR_CYAN{}, WS2812_COLOR_GREEN{};
struct Test_Light
{
    void Set_Color(Struct_WS2812_Color, float) {}
};
inline Test_Light BSP_WS2812;
