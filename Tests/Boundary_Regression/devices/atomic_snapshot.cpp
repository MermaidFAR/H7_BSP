/** @brief 模拟恢复中断后立即出现的新一帧，验证复制在临界区内完成。 */
#include "sys_critical.h"
#include <cassert>

extern "C" void copy_from_c(uint32_t out[2], const uint32_t in[2]);

struct Pair
{
    uint32_t first, second;
};

static volatile uint64_t stamp = 0x1122334455667788ULL;
static Pair published = {1, 2};
static uint32_t samples[] = {3, 4};
static uint32_t mask, entries, releases;

extern "C" uint32_t Hil_Get_Interrupt_Mask()
{
    return mask;
}

extern "C" void Hil_Set_Interrupt_Mask(uint32_t value)
{
    mask = value;
    if (mask)
    {
        ++entries;
        return;
    }

    ++releases;
    ++stamp;
    ++published.first;
    ++published.second;
    ++samples[0];
    ++samples[1];
}

int main()
{
    const auto timestamp = SYS_Atomic_Copy(stamp);
    assert(timestamp == 0x1122334455667788ULL && stamp == timestamp + 1);
    const auto values = SYS_Atomic_Copy(published);
    assert(values.first == 2 && values.second == 3 && published.first == 3);
    uint32_t out[2] = {};
    copy_from_c(out, samples);
    assert(out[0] == 5 && out[1] == 6 && samples[0] == 6);
    assert(mask == 0 && entries == 3 && releases == 3);

    const uint32_t outer = SYS_Enter_Critical();
    const auto nested = SYS_Atomic_Copy(stamp);
    copy_from_c(out, samples);
    assert(mask == 1 && releases == 3 && nested == stamp && out[0] == samples[0]);
    SYS_Exit_Critical(outer);
    assert(mask == 0 && releases == 4 && nested + 1 == stamp && out[0] + 1 == samples[0]);
}
