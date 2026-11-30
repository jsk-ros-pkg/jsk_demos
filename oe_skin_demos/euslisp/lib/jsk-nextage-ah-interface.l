(load "package://nextage_tutorials/euslisp/jsk-nextage-interface.l")

(defclass nextage-ah-interface
  :super nextage-interface
  :slots (hand-actions- hand-joint-names-))

(defmethod nextage-ah-interface
  (:init (&rest args &key (allow-hand-only nil) &allow-other-keys)
    ;; TODO: we should create amazing-hand-interface and remove allow-hand-only
    (prog1
      (send-super* :init args)
      (setq hand-actions- (make-hash-table))
      (setq hand-joint-names- (make-hash-table))
      (dolist (arm (list :rarm :larm))
        (let* ((controller-name (format nil "/~A_hand/position_joint_trajectory_controller"
                                        (send self :arm2side arm)))
               (action-name (format nil "~A/follow_joint_trajectory"
                                    controller-name))
               (joint-names (ros::get-param (format nil "~A/joints" controller-name) nil))
               action)
          (sethash arm hand-joint-names- joint-names)
          (when (or allow-hand-only (not (send self :simulation-modep)))
            (setq action
                  (instance ros::simple-action-client :init action-name
                            control_msgs::FollowJointTrajectoryAction
                            :groupname groupname))
            (if (send action :wait-for-server 3)
                (sethash arm hand-actions- action)
              (ros::ros-warn "~A is not responding" action-name)))))))
  (:arm2side (arm)
    (case arm
      (:rarm "right")
      (:larm "left")
      (t nil)))
  (:hand-level-vector (arm lv tm &key (wait t))
    (let ((action (gethash arm hand-actions-))
          (names (gethash arm hand-joint-names-)))
      (cond
        ((null action)
         (ros::ros-warn "hand action for ~A is not available" arm)
         nil)
        ((null names)
         (ros::ros-warn "joint names for ~A hand are not available" arm)
         nil)
        ((/= (length lv) (length names))
         (ros::ros-warn
          "hand level-vector length ~A does not match joint names length ~A for ~A"
          (length lv) (length names) arm)
         nil)
        (t
         (let ((goal (instance control_msgs::FollowJointTrajectoryActionGoal :init))
               (trajectory (instance trajectory_msgs::JointTrajectory :init))
               (result nil))
           (send trajectory :joint_names names)
           (send trajectory :points
                 (list (instance trajectory_msgs::JointTrajectoryPoint
                                 :init
                                 :positions lv
                                 :time_from_start (ros::time (/ tm 1000.0)))))
           (send goal :goal :trajectory trajectory)
           (send action :send-goal goal)
           (when wait
             (send action :wait-for-result)
             (setq result (send action :get-result))
             (when (and result (/= (send result :error_code) 0))
               (warning-message
                3
                ":hand-level-vector error code ~A returns from JTA: ~A~%"
                (send result :error_code) (send result :error_string))))
           result))))))

(defun nextage-ah-init ()
  (if (not (boundp '*ri*))
      (setq *ri* (instance nextage-ah-interface :init)))
  (if (not (boundp '*nextage*))
      (setq *nextage* (instance nextageopen-robot :init))))
