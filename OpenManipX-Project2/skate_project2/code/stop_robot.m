% stop the run without dropping the arm: hold the present position with the servos' own
% position control. The goal position is written first (ignored in current mode), so after
% the mode switch the servos hold where the arm is. Torque is off only during the switch.
% A failed read returns zeros (-180 deg), so the read is retried. If it never succeeds the
% bus is down (usually joint 1, ID 11): a mode switch would turn the torque off and could not
% be re-armed, so the mode is left alone and the last currents (gravity hold) stay applied.

function stop_robot(robot)
    try
        ok = false;
        for attempt = 1:5
            r = robot.getJointsReadings();
            if all(isfinite(r(1,:))) && all(abs(r(1,:)) < 170)
                ok = true;
                break;
            end
        end
        if ~ok
            fprintf(2,"stop_robot: NO VALID READING (bus down). SUPPORT THE ARM. Mode not changed; last currents stay applied.\n");
            return;
        end
        robot.writeJoints(r(1,:));
        robot.writeMode('p');
        robot.writeJoints(r(1,:));
    catch
        fprintf(2,"stop_robot: communication error. SUPPORT THE ARM.\n");
    end
end
