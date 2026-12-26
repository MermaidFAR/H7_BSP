#include <stdint.h>
#define HAL_ERROR 1
struct UART_HandleTypeDef {};
struct Struct_UART_Manage_Object { UART_HandleTypeDef *UART_Handler; };
inline Struct_UART_Manage_Object *UART_Get_Manage_Object(const UART_HandleTypeDef *) { return nullptr; }
inline uint8_t UART_Transmit_Data(UART_HandleTypeDef *, uint8_t *, uint16_t) { return 1; }
