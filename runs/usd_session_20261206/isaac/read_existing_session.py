"""Read-only payload for the existing Kit python_server; never opens a stage."""
import json
import os
from datetime import datetime, timezone
import carb.settings
import omni.kit.app
import omni.timeline
import omni.usd

app = omni.kit.app.get_app()
settings = carb.settings.get_settings()
ctx = omni.usd.get_context()
stage = ctx.get_stage()
timeline = omni.timeline.get_timeline_interface()
manager = app.get_extension_manager()
extensions = manager.get_extensions()


def layer_info(layer):
    return {'identifier': layer.identifier, 'real_path': layer.realPath,
            'anonymous': layer.anonymous, 'dirty': layer.dirty,
            'permission_to_edit': layer.permissionToEdit,
            'permission_to_save': layer.permissionToSave}


result = {
    'observed_at': datetime.now(timezone.utc).isoformat(),
    'pid': os.getpid(), 'uid': os.getuid(), 'cwd': os.getcwd(),
    'session_id': os.getsid(0),
    'app_name': settings.get('/app/name'),
    'app_version': settings.get('/app/version'),
    'ros_environment': {key: os.environ.get(key) for key in
                        ('ROS_DISTRO', 'ROS_DOMAIN_ID', 'RMW_IMPLEMENTATION')},
    'python_server': {key: settings.get('/exts/isaacsim.code_editor.python_server/' + key)
                      for key in ('host', 'port', 'require_auth')},
    'timeline': {'playing': timeline.is_playing(), 'stopped': timeline.is_stopped(),
                 'current_time_s': timeline.get_current_time()},
    'extensions': [{'id': e.get('id'), 'name': e.get('name'),
                    'enabled': e.get('enabled')}
                   for e in extensions],
    'stage': None,
    'scope': 'Read-only session and composed prim inventory; no message publication or sensor-frequency verification.',
}
if stage is not None:
    prims = list(stage.Traverse())
    relevant = []
    for prim in prims:
        type_name = prim.GetTypeName()
        names = ' '.join((str(prim.GetPath()), type_name, ' '.join(prim.GetAppliedSchemas()))).lower()
        if any(term in names for term in ('camera', 'lidar', 'imu', 'omnigraph', 'ros2', 'actiongraph')):
            attributes = {}
            for key in ('node:type', 'inputs:topicName', 'inputs:frameId',
                        'inputs:domainId', 'inputs:useDomainIDEnvVar',
                        'inputs:nodeNamespace', 'inputs:targetPrim',
                        'inputs:renderProductPath', 'cameraProjectionType',
                        'sensorModelPluginName'):
                attribute = prim.GetAttribute(key)
                if attribute and attribute.HasValue():
                    attributes[key] = str(attribute.Get())
            relevant.append({'path': str(prim.GetPath()), 'type': type_name,
                             'active': prim.IsActive(), 'attributes': attributes})
    result['stage'] = {
        'root_layer': layer_info(stage.GetRootLayer()),
        'session_layer': layer_info(stage.GetSessionLayer()),
        'used_layers': [layer_info(layer) for layer in stage.GetUsedLayers()],
        'default_prim': str(stage.GetDefaultPrim().GetPath()),
        'prim_count': len(prims), 'sensor_and_graph_prims': relevant,
    }
print(json.dumps(result, indent=2, ensure_ascii=False, default=str))
