"""Metadata captured under the same lock as the control frame."""
import uuid

INSTANCE = uuid.uuid4().hex


def snapshot(engine, identity):
    running = engine.state == 'RUNNING'
    phase = engine.debug.get('control_mode') if running else engine.state
    if running and (engine.motion_tick is None or phase == 'PREHEAT'):
        phase = 'PREHEAT'
    elif running and phase != 'STARTUP_HOLD':
        phase = 'TRACKING'
    return dict(identity, instance_id=INSTANCE, phase=phase,
                run_generation=engine.run_generation,
                preheat_count=engine.preheat_count, preheat_frames=10,
                fifo_length=len(getattr(engine.controller,'fifo',())),
                sample_valid=phase == 'TRACKING',
                ghost_elapsed_s=(engine.ghost_elapsed(engine.latest.tick_ms)
                                 if running and engine.latest is not None else None))
