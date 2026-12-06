import json,time
import rclpy
from rclpy.action import ActionClient
from nav2_msgs.action import ComputePathToPose,SmoothPath
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
rclpy.init()
node=rclpy.create_node('component_action_audit')
def wait(future):
    rclpy.spin_until_future_complete(node,future,timeout_sec=20)
    if not future.done():raise TimeoutError('ROS request timeout')
    return future.result()
def transition(name,state):
    client=node.create_client(ChangeState,'/'+name+'/change_state')
    assert client.wait_for_service(timeout_sec=15)
    result=wait(client.call_async(ChangeState.Request(transition=Transition(id=state))))
    assert result.success,(name,state)
    print(json.dumps({'node':name,'transition':state,'success':result.success}),flush=True)
def action(client,goal,label):
    assert client.wait_for_server(timeout_sec=15)
    handle=wait(client.send_goal_async(goal))
    result=wait(handle.get_result_async())
    print(json.dumps({'case':label,'accepted':handle.accepted,'status':result.status,'result':str(result.result)}),flush=True)
    return result
for name in ['planner_server','smoother_server']:
    transition(name,1);transition(name,3)
planner=ActionClient(node,ComputePathToPose,'/compute_path_to_pose')
goal=ComputePathToPose.Goal();goal.use_start=True;goal.planner_id='GridBased'
for pose,x in [(goal.start,0.),(goal.goal,2.)]:
    pose.header.frame_id='map';pose.pose.position.x=x;pose.pose.orientation.w=1.
result=action(planner,goal,'valid_plan')
smoother=ActionClient(node,SmoothPath,'/smooth_path')
request=SmoothPath.Goal();request.path=result.result.path;request.smoother_id='SmoothPath';request.max_smoothing_duration.sec=2
action(smoother,request,'valid_smooth')
action(smoother,SmoothPath.Goal(),'empty_path')
goal.planner_id='missing_plugin'
action(planner,goal,'invalid_planner')
for name in ['smoother_server','planner_server']:
    for state in [4,2,5]:transition(name,state)
node.destroy_node();rclpy.shutdown()
