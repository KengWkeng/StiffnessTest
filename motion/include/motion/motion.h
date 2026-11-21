#ifndef MOTION_MOTION_H
#define MOTION_MOTION_H

// 可复用运动模块公开头入口。应用与刚度适配请只依赖本目录头文件。
// 详见 motion/FROZEN.md。

#include "motion/axis.h"
#include "motion/capabilities.h"
#include "motion/client.h"
#include "motion/command.h"
#include "motion/constraints.h"
#include "motion/csp.h"
#include "motion/cycle.h"
#include "motion/ipc.h"
#include "motion/motion_service.h"
#include "motion/planner.h"
#include "motion/reference.h"
#include "motion/reference_source.h"
#include "motion/result.h"
#include "motion/runtime.h"
#include "motion/safety.h"
#include "motion/simulated_runtime.h"
#include "motion/stiffness_adapt.h"
#include "motion/types.h"
#include "motion/units.h"

#endif  // MOTION_MOTION_H
