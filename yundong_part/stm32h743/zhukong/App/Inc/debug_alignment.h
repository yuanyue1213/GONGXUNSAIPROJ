#ifndef DEBUG_ALIGNMENT_H
#define DEBUG_ALIGNMENT_H
#include "task_protocol.h"
void DebugAlignment_Reset(void);
bool DebugAlignment_Active(void);
bool DebugAlignment_Center(TaskVisionKind kind,unsigned target);
bool DebugAlignment_Parallel(TaskVisionKind kind,unsigned target);
bool DebugAlignment_Undo(void);
#endif
