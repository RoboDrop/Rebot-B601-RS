/* Offline-only CAN sink. No USB, sockets, hardware library, or forwarding.
 * Loaded in a separate test process, verified by a unique symbol BEFORE the
 * MotorBridge controller is constructed. Never use in the running server.
 */
#include <stdint.h>
#include <string.h>
typedef struct { uint32_t id; uint8_t type, len, data[8]; } Message;
static Message last;
static uint32_t writes;
uint32_t rebot_offline_capture_marker(void) { return 0x52425431; }
uint32_t CAN_Initialize(uint16_t h, uint16_t b, uint8_t c, uint32_t d, uint16_t e) { return 0; }
uint32_t CAN_Uninitialize(uint16_t h) { return 0; }
uint32_t CAN_Read(uint16_t h, void *m, void *t) { return 0x20; }
uint32_t CAN_Write(uint16_t h, const Message *m) { last = *m; writes++; return 0; }
uint32_t rebot_capture_count(void) { return writes; }
void rebot_capture_last(Message *m) { *m = last; }
