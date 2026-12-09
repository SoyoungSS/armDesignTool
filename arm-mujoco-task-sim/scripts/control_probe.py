"""One control call on isolated model/data; no task completion claims."""
import copy
from runtime import mj, np


def check(module, model, data, contract, directory):
    isolated = copy.copy(model)
    probe = mj.MjData(isolated)
    state = np.empty(mj.mj_stateSize(model, mj.mjtState.mjSTATE_INTEGRATION))
    mj.mj_getState(model, data, state, mj.mjtState.mjSTATE_INTEGRATION)
    mj.mj_setState(isolated, probe, state, mj.mjtState.mjSTATE_INTEGRATION)
    mj.mj_forward(isolated, probe)
    directory.mkdir(parents=True, exist_ok=True)
    try:
        controller = module.create(isolated, probe, copy.deepcopy(contract), directory)
        before = (probe.qpos.copy(), probe.qvel.copy(), float(probe.time))
        result = controller.control(isolated, probe)
        if not (np.array_equal(before[0], probe.qpos) and np.array_equal(before[1], probe.qvel) and before[2] == probe.time):
            raise ValueError('Controller overwrote physical state in initial control call')
        if not isinstance(result, dict) or 'phase' not in result or 'cycle' not in result:
            raise ValueError('Control must return phase and cycle')
        if not np.isfinite(probe.ctrl).all():
            raise ValueError('Nonfinite initial actuator command')
        return dict(status='passed', scope='One isolated initial control call; no physics or task success proof')
    except Exception as error:
        return dict(status='failed', error=repr(error), scope='Isolated initial control call')
