/* step107: libopus の作業用(疑似スタック)を渡す。未検証 */
#include "opus_config.h"
#include "stack_alloc.h"
#include "opus_esp.h"

void opus_esp_stack(char* base) {
  if (scratch_ptr != base) opus_stack_peak = base;   /* 場所が変わったら測り直す */
  scratch_ptr = base;
  global_stack = base;
}

long opus_esp_peak(void) {
  return scratch_ptr ? (long)(opus_stack_peak - scratch_ptr) : 0;
}
