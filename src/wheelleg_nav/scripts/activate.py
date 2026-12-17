#!/usr/bin/env python3
"""Use ROS lifecycle services directly for Humble installations with mixed binary versions."""
import rclpy
from lifecycle_msgs.srv import ChangeState, GetState

def main():
    rclpy.init()
    node=rclpy.create_node('experiment_bringup')
    nodes=['map_server','amcl','controller_server','smoother_server','planner_server','behavior_server','bt_navigator','waypoint_follower','velocity_smoother']
    def call(name,kind,req):
        cli=node.create_client(kind,'/'+name+('/get_state' if kind==GetState else '/change_state'))
        if not cli.wait_for_service(timeout_sec=75):
            raise RuntimeError('Missing service '+name)
        f=cli.call_async(req)
        rclpy.spin_until_future_complete(node,f,timeout_sec=45)
        if not f.done():
            raise RuntimeError('Timeout '+name)
        return f.result()
    for step in (1,2):
        for name in nodes:
            state=call(name,GetState,GetState.Request()).current_state.id
            if state==step:
                req=ChangeState.Request()
                req.transition.id=1 if step==1 else 3
                print(step,name,flush=True)
                if not call(name,ChangeState,req).success:
                    raise RuntimeError('Cannot transition '+name)
    for name in nodes:
        assert call(name,GetState,GetState.Request()).current_state.id==3,name
    print('Nav2 ACTIVE',flush=True)
    node.destroy_node()
    rclpy.shutdown()
if __name__=='__main__':
    main()
