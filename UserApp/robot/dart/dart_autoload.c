/**
 * @file dart_autoload.c
 * @brief 飞镖架自动装填/储能时序状态机实现
 */
#include "dart_autoload.h"

#include <stddef.h>

#include "bsp_dwt.h"
#include "bsp_log.h"
#include "user_lib.h"

struct DartAutoInstance {
  ShootDartInstance* shoot;
  LoaderDartInstance* loader;

  /* ---- 配置分发(Init 时一次写入, 不留 config 副本) ---- */
  float load_pull_deg;
  float load_pull_speed_dps;
  float load_hook_release_deg;
  float load_hook_speed_dps;
  uint32_t load_hook_settle_ms;
  uint32_t stopper_open_hold_ms;
  uint32_t dart_drop_settle_ms;
  uint32_t step_timeout_ms;
  uint32_t feed_timeout_ms;
  uint8_t storage_init_cnt;

  /* ---- 运行状态 ---- */
  DartAuto_State_e state;
  uint32_t state_start_ms;
  uint32_t fault_state;
  bool enabled;
  bool counts_ready;
  bool pending_load;
  bool pending_fire;
  uint8_t carriage_loaded;
  uint8_t platform_loaded;
  uint8_t storage_left;
};

static void AutoEnter(DartAutoInstance* inst, DartAuto_State_e state, uint32_t now) {
  inst->state = state;
  inst->state_start_ms = now;
}

static void AutoFault(DartAutoInstance* inst, uint32_t now) {
  if (inst->state == DART_AUTO_FAULT) return;
  inst->fault_state = (uint32_t)inst->state;
  if (inst->shoot != NULL && inst->shoot->ext.enabled) ShootDartExtFault(inst->shoot);
  LoaderDartSetSafeHold(inst->loader);
  inst->pending_load = false;
  inst->pending_fire = false;
  AutoEnter(inst, DART_AUTO_FAULT, now);
  LOGERROR("[dart] auto load fault at state %d", (int)inst->fault_state);
}

/* 开始第二发及以后的下方装填流程: 进入 shoot 外部接管并准备平台/挡块/丝杆 */
static bool AutoStartLoadSequence(DartAutoInstance* inst, uint32_t now) {
  if (inst->shoot != NULL) {
    ShootDartExtTakeover(inst->shoot, true);
    if (!inst->shoot->ext.enabled) {
      AutoFault(inst, now);
      return false;
    }
    ShootDartExtSetTrigger(inst->shoot, true);
    ShootDartExtSetBelt(inst->shoot, inst->shoot->belt.home_deg, inst->shoot->belt.home_speed_dps, BELT_MOVE_HOME);
  }
  AutoEnter(inst, DART_AUTO_LOAD_PREP, now);
  return true;
}

DartAutoInstance* DartAutoInit(const DartAutoLoad_Init_Config_s* cfg, ShootDartInstance* shoot,
                              LoaderDartInstance* loader) {
  DartAutoInstance* inst = (DartAutoInstance*)zmalloc(sizeof(DartAutoInstance));
  inst->shoot = shoot;
  inst->loader = loader;

  inst->load_pull_deg = cfg->load_pull_deg;
  inst->load_pull_speed_dps = cfg->load_pull_speed_dps;
  inst->load_hook_release_deg = cfg->load_hook_release_deg;
  inst->load_hook_speed_dps = cfg->load_hook_speed_dps;
  inst->load_hook_settle_ms = cfg->load_hook_settle_ms;
  inst->stopper_open_hold_ms = cfg->stopper_open_hold_ms;
  inst->dart_drop_settle_ms = cfg->dart_drop_settle_ms;
  inst->step_timeout_ms = cfg->step_timeout_ms;
  inst->feed_timeout_ms = cfg->feed_timeout_ms;
  inst->storage_init_cnt = cfg->storage_init_cnt;

  inst->state = DART_AUTO_IDLE;
  inst->state_start_ms = (uint32_t)DWT_GetTimeline_ms();
  inst->fault_state = 0;
  inst->enabled = false;
  /* 全功能: 等待校准完成后由 Task 复位计数; loader-only: 直接使用初始弹位 */
  inst->counts_ready = (shoot == NULL);
  inst->pending_load = false;
  inst->pending_fire = false;
  inst->carriage_loaded = 1;
  inst->platform_loaded = 1;
  inst->storage_left = inst->storage_init_cnt;
  return inst;
}

void DartAutoSetEnabled(DartAutoInstance* inst, bool enabled) {
  if (inst == NULL) return;
  inst->enabled = enabled;
  if (!enabled) {
    inst->pending_load = false;
    inst->pending_fire = false;
    if (inst->shoot != NULL && inst->shoot->ext.enabled) ShootDartExtTakeover(inst->shoot, false);
    if (inst->state != DART_AUTO_FAULT && inst->state != DART_AUTO_EMPTY && inst->state != DART_AUTO_IDLE)
      AutoEnter(inst, DART_AUTO_IDLE, (uint32_t)DWT_GetTimeline_ms());
  }
}

void DartAutoReset(DartAutoInstance* inst) {
  if (inst == NULL) return;
  if (inst->shoot != NULL && inst->shoot->ext.enabled) ShootDartExtTakeover(inst->shoot, false);
  inst->pending_load = false;
  inst->pending_fire = false;
  inst->carriage_loaded = 1;
  inst->platform_loaded = 1;
  inst->storage_left = inst->storage_init_cnt;
  inst->counts_ready = true;
  inst->fault_state = 0;
  AutoEnter(inst, DART_AUTO_IDLE, (uint32_t)DWT_GetTimeline_ms());
}

void DartAutoCommandLoad(DartAutoInstance* inst) {
  if (inst != NULL) inst->pending_load = true;
}

void DartAutoCommandFire(DartAutoInstance* inst) {
  if (inst != NULL) inst->pending_fire = true;
}

void DartAutoTask(DartAutoInstance* inst) {
  if (inst == NULL) return;
  uint32_t now = (uint32_t)DWT_GetTimeline_ms();
  ShootDartInstance* shoot = inst->shoot;
  LoaderDartInstance* loader = inst->loader;
  const bool loader_only = (shoot == NULL);

  /* ---- 非激活/异常状态优先处理 ---- */
  if (!inst->enabled) {
    if (!loader_only && shoot->ext.enabled) ShootDartExtTakeover(shoot, false);
    inst->pending_load = false;
    inst->pending_fire = false;
    if (inst->state != DART_AUTO_IDLE && inst->state != DART_AUTO_FAULT && inst->state != DART_AUTO_EMPTY)
      AutoEnter(inst, DART_AUTO_IDLE, now);
    return;
  }
  if (!loader_only && shoot->debug.enabled) {
    if (shoot->ext.enabled) ShootDartExtTakeover(shoot, false);
    inst->pending_load = false;
    inst->pending_fire = false;
    if (inst->state != DART_AUTO_IDLE) AutoEnter(inst, DART_AUTO_IDLE, now);
    return;
  }
  if (!loader_only && shoot->state == DART_STATE_CALIBRATING) {
    if (shoot->ext.enabled) ShootDartExtTakeover(shoot, false);
    inst->counts_ready = false;
    inst->pending_load = false;
    inst->pending_fire = false;
    if (inst->state != DART_AUTO_IDLE) AutoEnter(inst, DART_AUTO_IDLE, now);
    return;
  }
  if (!loader_only && shoot->state == DART_STATE_FAULT) {
    if (inst->state != DART_AUTO_FAULT) {
      inst->fault_state = (uint32_t)inst->state;
      if (shoot->ext.enabled) ShootDartExtTakeover(shoot, false);
      LoaderDartSetSafeHold(loader);
      inst->pending_load = false;
      inst->pending_fire = false;
      AutoEnter(inst, DART_AUTO_FAULT, now);
    }
    return;
  }
  if (!loader_only && !shoot->is_calibrated) {
    if (shoot->ext.enabled) ShootDartExtTakeover(shoot, false);
    inst->counts_ready = false;
    inst->pending_load = false;
    inst->pending_fire = false;
    if (inst->state != DART_AUTO_IDLE) AutoEnter(inst, DART_AUTO_IDLE, now);
    return;
  }

  /* 校准刚完成(或重新校准后): 弹位计数复位为初始状态 */
  if (!loader_only && !inst->counts_ready) {
    inst->carriage_loaded = 1;
    inst->platform_loaded = 1;
    inst->storage_left = inst->storage_init_cnt;
    inst->counts_ready = true;
  }
  if (inst->state == DART_AUTO_FAULT) {
    return;
  }

  /* 调试档会暂时关闭自动状态机(READY 被重置为 IDLE); 切回自动档时若 shoot 仍处于 READY(已储能)
   * 且滑台有弹, 恢复自动 READY, 否则后续中->上发射沿会被丢弃 */
  if (!loader_only && inst->state == DART_AUTO_IDLE && shoot->state == DART_STATE_READY &&
      !shoot->ext.enabled && inst->carriage_loaded) {
    AutoEnter(inst, DART_AUTO_READY, now);
  }

  /* ---- 处理来自左开关的请求 ---- */
  if (inst->pending_load) {
    inst->pending_load = false;
    bool can_start = (inst->state == DART_AUTO_IDLE || inst->state == DART_AUTO_EMPTY) &&
                     (loader_only || (shoot->state == DART_STATE_IDLE && !shoot->recovery_retract));
    if (can_start) {
      if (inst->state == DART_AUTO_EMPTY) {
        /* 补充装填: 储存轨道重新有弹, 从放弹/下方装填继续 */
        inst->carriage_loaded = 0;
        inst->platform_loaded = 0;
        inst->storage_left = inst->storage_init_cnt;
      }
      if (!loader_only && inst->carriage_loaded) {
        /* 首发在滑台上: 直接走 shoot 内部 CHARGE 时序, 装填机构不动 */
        ShootDartSetCommand(shoot, DART_CMD_CHARGE);
        AutoEnter(inst, DART_AUTO_FIRST_CHARGING, now);
      } else if (loader_only && inst->carriage_loaded) {
        /* loader-only: 首发已预装, 装填机构不动, 直接进入待发(中->上模拟发射后再装下一发) */
        AutoEnter(inst, DART_AUTO_READY, now);
      } else if (inst->platform_loaded) {
        /* 过渡台已有飞镖(第二发): 直接进入下方装填 */
        if (!AutoStartLoadSequence(inst, now)) {
                return;
        }
      } else {
        /* 第三发及以后(含补充装填): 先放一发落到升高态过渡台, 再下方装填 */
        if (inst->storage_left == 0) inst->storage_left = inst->storage_init_cnt;
        if (inst->storage_left > 0) {
          LoaderDartSetLift(loader, true);
          LoaderDartSetStopper(loader, false);
          AutoEnter(inst, DART_AUTO_FEED_PREP, now);
        } else {
          AutoEnter(inst, DART_AUTO_EMPTY, now);
        }
      }
    }
  }

  if (inst->pending_fire) {
    inst->pending_fire = false;
    bool fire_accepted = false;
    if (inst->state == DART_AUTO_READY) {
      if (loader_only) {
        AutoEnter(inst, DART_AUTO_FIRING, now);
        fire_accepted = true;
      } else if (shoot->state == DART_STATE_READY && !shoot->ext.enabled) {
        ShootDartSetCommand(shoot, DART_CMD_FIRE);
        AutoEnter(inst, DART_AUTO_FIRING, now);
        fire_accepted = true;
      }
    }
    if (!fire_accepted && !loader_only) {
      LOGWARNING("[dart] auto fire ignored: auto_state=%d (need READY=%d), shoot_state=%d (need READY=%d), ext=%d",
                 (int)inst->state, (int)DART_AUTO_READY, (int)shoot->state, (int)DART_STATE_READY,
                 shoot->ext.enabled ? 1 : 0);
    }
  }

  /* ---- 状态推进 ---- */
  bool timed = true;
  uint32_t timeout_ms = inst->step_timeout_ms;

  switch (inst->state) {
    case DART_AUTO_IDLE:
    case DART_AUTO_READY:
    case DART_AUTO_EMPTY:
    case DART_AUTO_FAULT:
      timed = false;
      break;

    case DART_AUTO_FIRST_CHARGING:
      timed = false;
      if (!loader_only && shoot->state == DART_STATE_READY) AutoEnter(inst, DART_AUTO_READY, now);
      break;

    case DART_AUTO_FIRING:
      timed = false;
      if (loader_only || shoot->state == DART_STATE_IDLE) {
        inst->carriage_loaded = 0;
        AutoEnter(inst, DART_AUTO_IDLE, now);
      }
      break;

    case DART_AUTO_FEED_PREP:
      timeout_ms = inst->feed_timeout_ms;
      LoaderDartSetLift(loader, true);
      LoaderDartSetStopper(loader, false);
      if (LoaderDartLiftSettled(loader) && LoaderDartStopperSettled(loader))
        AutoEnter(inst, DART_AUTO_FEED_OPEN, now);
      break;

    case DART_AUTO_FEED_OPEN:
      timeout_ms = inst->feed_timeout_ms;
      LoaderDartSetStopper(loader, true);
      if (LoaderDartStopperSettled(loader)) AutoEnter(inst, DART_AUTO_FEED_HOLD, now);
      break;

    case DART_AUTO_FEED_HOLD:
      timeout_ms = inst->step_timeout_ms;
      LoaderDartSetStopper(loader, true);
      if (now - inst->state_start_ms >= inst->stopper_open_hold_ms)
        AutoEnter(inst, DART_AUTO_FEED_CLOSE, now);
      break;

    case DART_AUTO_FEED_CLOSE:
      timeout_ms = inst->feed_timeout_ms;
      LoaderDartSetStopper(loader, false);
      if (LoaderDartStopperSettled(loader)) {
        if (inst->storage_left > 0) inst->storage_left--;
        inst->platform_loaded = 1;
        AutoEnter(inst, DART_AUTO_FEED_DROP, now);
      }
      break;

    case DART_AUTO_FEED_DROP:
      if (now - inst->state_start_ms >= inst->dart_drop_settle_ms) {
        if (!AutoStartLoadSequence(inst, now)) {
                return;
        }
      }
      break;

    case DART_AUTO_LOAD_PREP:
      LoaderDartSetLift(loader, true);
      LoaderDartSetStopper(loader, false);
      if (loader_only) {
        if (LoaderDartLiftSettled(loader) && LoaderDartStopperSettled(loader))
          AutoEnter(inst, DART_AUTO_LOAD_PULL_LOWER, now);
      } else {
        ShootDartExtSetTrigger(shoot, true);
        ShootDartExtSetBelt(shoot, shoot->belt.home_deg, shoot->belt.home_speed_dps, BELT_MOVE_HOME);
        if (LoaderDartLiftSettled(loader) && LoaderDartStopperSettled(loader) &&
            ShootDartExtBeltReached(shoot, shoot->belt.home_deg, shoot->belt.pos_tol_deg))
          AutoEnter(inst, DART_AUTO_LOAD_PULL_LOWER, now);
      }
      break;

    case DART_AUTO_LOAD_PULL_LOWER:
      LoaderDartSetLift(loader, false);
      if (loader_only) {
        if (LoaderDartLiftSettled(loader)) AutoEnter(inst, DART_AUTO_LOAD_LIFT_UP, now);
      } else {
        ShootDartExtSetBelt(shoot, inst->load_pull_deg, inst->load_pull_speed_dps, BELT_MOVE_CHARGE);
        if (ShootDartExtBeltReached(shoot, inst->load_pull_deg, shoot->belt.pos_tol_deg) &&
            LoaderDartLiftSettled(loader))
          AutoEnter(inst, DART_AUTO_LOAD_TRIGGER_RELEASE, now);
      }
      break;

    case DART_AUTO_LOAD_TRIGGER_RELEASE:
      ShootDartExtSetTrigger(shoot, false);
      if (now - inst->state_start_ms >= shoot->servo.settle_ms)
        AutoEnter(inst, DART_AUTO_LOAD_HOOK, now);
      break;

    case DART_AUTO_LOAD_HOOK: {
      float hook_pos = inst->load_pull_deg - inst->load_hook_release_deg;
      ShootDartExtSetBelt(shoot, hook_pos, inst->load_hook_speed_dps, BELT_MOVE_NORMAL);
      if (ShootDartExtBeltReached(shoot, hook_pos, shoot->belt.pos_tol_deg))
        AutoEnter(inst, DART_AUTO_LOAD_HOOK_SETTLE, now);
      break;
    }

    case DART_AUTO_LOAD_HOOK_SETTLE:
      if (now - inst->state_start_ms >= inst->load_hook_settle_ms)
        AutoEnter(inst, DART_AUTO_LOAD_LIFT_UP, now);
      break;

    case DART_AUTO_LOAD_LIFT_UP:
      LoaderDartSetLift(loader, true);
      if (LoaderDartLiftSettled(loader)) {
        if (loader_only) {
          inst->carriage_loaded = 1;
          inst->platform_loaded = 0;
          AutoEnter(inst, DART_AUTO_READY, now);
        } else {
          AutoEnter(inst, DART_AUTO_LOAD_TRIGGER_CATCH, now);
        }
      }
      break;

    case DART_AUTO_LOAD_TRIGGER_CATCH:
      ShootDartExtSetTrigger(shoot, true);
      if (now - inst->state_start_ms >= shoot->servo.settle_ms)
        AutoEnter(inst, DART_AUTO_LOAD_CHARGE_PULL, now);
      break;

    case DART_AUTO_LOAD_CHARGE_PULL:
      ShootDartExtSetBelt(shoot, shoot->belt.charge_deg, shoot->belt.charge_speed_dps, BELT_MOVE_CHARGE);
      if (ShootDartExtBeltReached(shoot, shoot->belt.charge_deg, shoot->belt.charge_tol_deg))
        AutoEnter(inst, DART_AUTO_LOAD_RETRACT, now);
      break;

    case DART_AUTO_LOAD_RETRACT:
      ShootDartExtSetBelt(shoot, shoot->belt.home_deg, shoot->belt.home_speed_dps, BELT_MOVE_HOME);
      if (ShootDartExtBeltReached(shoot, shoot->belt.home_deg, shoot->belt.pos_tol_deg)) {
        ShootDartExtFinish(shoot, true);
        inst->carriage_loaded = 1;
        inst->platform_loaded = 0;
        AutoEnter(inst, DART_AUTO_READY, now);
      }
      break;

    default:
      break;
  }

  if (timed && (now - inst->state_start_ms) > timeout_ms) {
    AutoFault(inst, now);
  }
}
