#ifndef HIL_BSP_W25Q64JV_H
#define HIL_BSP_W25Q64JV_H

// 健康服务只读取板载闪存初始化状态，测试场景使用正常启动的闪存。
struct Hil_Flash
{
    bool Is_Initialized() const { return true; }
};
inline Hil_Flash BSP_W25Q64JV;
#endif
