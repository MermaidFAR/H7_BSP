/** @brief 模拟 CNT 首读与 UIF 检查之间回绕，以及 TIM5 更新中断尚未执行的窗口。 */
#include "sys_timestamp.h"
#include "sys_critical.h"
#include <cassert>

extern "C" uint64_t Read_From_C(void);
static uint32_t Mask;

uint32_t SYS_Enter_Critical()
{
    const uint32_t saved = Mask;
    Mask = 1;
    return saved;
}

void SYS_Exit_Critical(uint32_t saved)
{
    assert(Mask == 1);
    Mask = saved;
}

int main()
{
    constexpr uint64_t hour = 3600000000ULL;
    TIM_TypeDef hw = {3599999999U, false, false};
    TIM_HandleTypeDef timer = {&hw};
    SYS_Timestamp.Init(&timer);
    const auto before = Read_From_C();
    assert(!Mask && before == hour - 1);

    Mask = 1;
    hw.Wrap_On_Flag_Read = true;
    assert(SYS_Timestamp_Get_Microsecond() - before == 3);
    assert(Read_From_C() == hour + 2 && Mask == 1);
    hw.Update = false;
    SYS_Timestamp.TIM_3600s_PeriodElapsedCallback();
    Mask = 0;
    assert(Read_From_C() == hour + 2 && !Mask);
    SYS_Timestamp.TIM_3600s_PeriodElapsedCallback();
    assert(Read_From_C() == 2 * hour + 2);
    assert(SYS_Timestamp.Get_Current_Timestamp() == Read_From_C());
    assert(SYS_Timestamp.Get_Now_Microsecond() == Read_From_C());

    // An independently bound clock must still read its own timer.
    TIM_TypeDef local_hw = {123456U, false, false};
    TIM_HandleTypeDef local_timer = {&local_hw};
    Class_Timestamp local;
    local.Init(&local_timer);
    assert(local.Get_Current_Timestamp() == 123456U && local.Get_Now_Microsecond() == 123456U);
}
