"""The V015.3 observation overlay must author source-time TF and a finite time range."""
from pathlib import Path
import pytest

try:
    from pxr import Sdf, Usd
except ImportError:
    HAS_USD = False
else:
    HAS_USD = True

pytestmark = pytest.mark.skipif(not HAS_USD, reason='requires existing Isaac offline USD Python')
ROOT = Path(__file__).resolve().parents[1]
SCENE = ROOT / 'scenes/Sentry_V015_3_RMUL2027_3V3.usda'
GRAPH = '/World/SRosFusion01/ROS2TransformTree'


def test_dynamic_tf_publisher_receives_simulation_source_time():
    stage = Usd.Stage.Open(str(SCENE))
    publisher = stage.GetPrimAtPath(GRAPH + '/TransformPublisher')
    assert publisher.GetAttribute('inputs:staticPublisher').Get() is False
    assert publisher.GetAttribute('inputs:timeStamp').GetConnections() == [
        Sdf.Path(GRAPH + '/ReadSimulationTime.outputs:simulationTime')]
    source = stage.GetPrimAtPath(GRAPH + '/ReadSimulationTime')
    assert source.GetAttribute('node:type').Get() == 'isaacsim.core.nodes.IsaacReadSimulationTime'
    assert source.GetAttribute('inputs:resetOnStop').Get() is True
    clock = stage.GetPrimAtPath('/World/SRosFusion01/ROS2Clock/ReadSimulationTime')
    assert source.GetAttribute('inputs:resetOnStop').Get() == clock.GetAttribute('inputs:resetOnStop').Get()
    # Timestamp authoring must not replace the existing graph execution trigger.
    assert publisher.GetAttribute('inputs:execIn').GetConnections() == [
        Sdf.Path(GRAPH + '/OnPlaybackTick.outputs:tick')]


def test_observation_scene_authors_sixty_second_range_without_unit_change():
    stage = Usd.Stage.Open(str(SCENE))
    assert stage.HasAuthoredTimeCodeRange()
    assert stage.GetStartTimeCode() == 0
    assert stage.GetEndTimeCode() == 3600
    assert stage.GetTimeCodesPerSecond() == 60
    assert stage.GetFramesPerSecond() == 60
    assert stage.GetMetadata('metersPerUnit') == 1
    assert stage.GetMetadata('upAxis') == 'Z'
