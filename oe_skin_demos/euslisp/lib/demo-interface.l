(load "package://oe_skin_demos/euslisp/lib/jsk-nextage-ah-interface.l")

(defmethod nextageopen-robot
  (:needle-manip-reset-pose ()
    (send *nextage* :angle-vector
          #f(0.0 -14.0837 -13.3522 -151.843 38.995 66.545 51.1981 -49.1737 35.7411 -121.792 -99.1309 -5.88059 118.341 0.0 50.0)))
  (:place-box-reset-pose ()
    (send *nextage* :angle-vector
          #f(0.0 -14.0837 -13.3522 -151.843 38.995 66.545 51.1981 -55.1639 34.5497 -134.624 -98.3937 -2.04915 103.541 0.0 50.0)))
  (:avoid-hot-reset-pose ()
    (send *nextage* :angle-vector
          #f(0.0 -14.0837 -13.3522 -151.843 38.995 66.545 51.1981 -17.3653 11.2214 -126.555 -36.5275 -59.5297 53.3151 0.0 41.0))))

(defmethod nextage-ah-interface
  (:start-grasp-needle (arm &key (wait t))
    (send self :hand-level-vector arm #f(1.0 -0.2 0.5 0 0.4 0 0.65 0.8) 1000 :wait wait))
  (:pre-grasp-needle (arm &key (wait t))
    (send self :hand-level-vector arm #f(0.6 -0.2 0.5 0 0.4 0 0.65 0.8) 1000 :wait wait))
  (:stop-grasp-needle (arm &key (wait t))
    (send self :hand-level-vector arm #f(0.6 -0.2 0.5 0 0.4 0 1.0 0.8) 1000 :wait wait))
  (:start-grasp-box (arm &key (wait t))
    (send self :hand-level-vector arm #f(1.0 -0.2 0.5 0 0.4 0 1.0 0.8) 1000 :wait wait))
  (:stop-grasp-box (arm &key (wait t))
    (send self :hand-level-vector arm #f(0.6 -0.2 0.5 0 0.4 0 1.0 0.8) 1000 :wait wait))
  (:stop-grasp-hot (arm &key (wait t))
    (send self :hand-level-vector arm #f(0 0 0 0 0 0 0 -1) 1000 :wait wait)))

(defclass demo-interface
  :super propertied-object
  :slots (fingertip-pressure-msg-
          fingertip-dir-msg-
          fingertip-temp-msg-
          excel-name-msg-
          rod-pose-msg-
          sensor-coords-))

(defmethod demo-interface
  (:init ()
    (setq fingertip-pressure-msg- nil)
    (setq fingertip-dir-msg- nil)
    (setq excel-name-msg- nil)
    (setq rod-pose-msg- nil)
    (setq sensor-coords- nil)
    (ros::subscribe "/sensor/pressure"
                    std_msgs::Float64MultiArray
                    #'send self :fingertip-pressure-cb
                    1)
    (ros::subscribe "/sensor/direction"
                    std_msgs::Float64MultiArray
                    #'send self :fingertip-dir-cb
                    1)
    (ros::subscribe "/sensor/real_temperature"
                    std_msgs::Float64MultiArray
                    #'send self :fingertip-temp-cb
                    1)
    (ros::subscribe "/sensor/excel_name"
                    std_msgs::String
                    #'send self :excel-name-cb
                    1)
    (ros::subscribe "/pressure_rod_pose/output"
                    geometry_msgs::PoseStamped
                    #'send self :rod-pose-cb
                    1))
  (:fingertip-pressure-cb (msg)
    (setq fingertip-pressure-msg- msg))
  (:fingertip-dir-cb (msg)
    (setq fingertip-dir-msg- msg))
  (:fingertip-temp-cb (msg)
    (setq fingertip-temp-msg- msg))
  (:excel-name-cb (msg)
    (setq excel-name-msg- msg))
  (:rod-pose-cb (msg)
    (setq rod-pose-msg- msg))
  (:pre-and-start-grasp-needle ()
    (ros::duration-sleep 10.0)
    (send *ri* :pre-grasp-needle :rarm)
    (ros::duration-sleep 1.0)  ;; TODO
    (send *ri* :start-grasp-needle :rarm)
    (ros::duration-sleep 1.0)  ;; TODO
    (ros::duration-sleep 100.0)
    (ros::ros-info "Release object in 3 seconds")
    (ros::duration-sleep 3.0)
    (send *ri* :stop-grasp-needle :rarm))
  (:start-grasp-needle-when-touched ()
    (ros::spin-once)
    (setq fingertip-pressure-msg- nil)
    (while (or (null fingertip-pressure-msg-)
               (every #'(lambda (x) (< x 5)) (send fingertip-pressure-msg- :data)))
      (unix::usleep 1000)
      (ros::spin-once))
    (send *ri* :pre-grasp-needle :rarm)
    (ros::duration-sleep 1.0)  ;; TODO
    (send *ri* :start-grasp-needle :rarm))
  (:setup-sensor-coords ()
    (let ((prev-av (send *nextage* :angle-vector)))
      (send *nextage* :needle-manip-reset-pose)
      (setq sensor-coords-
            (make-cascoords
              :pos (send (send *nextage* :LARM_JOINT5_Link_lk :copy-worldcoords)
                         :worldpos)))
      (send sensor-coords- :translate #f(175 50 -20) :world)
      (send (send *nextage* :larm :end-coords :parent) :assoc sensor-coords-)
      (send *nextage* :angle-vector prev-av)))
  (:check-grasp-needle ()
    (let (above-insert-coords insert-coords rod-coords needle-coords pickup-coords)
      ;; Initialize
      (send *ri* :stop-grasp-needle :rarm)
      (send *ri* :angle-vector (send *nextage* :needle-manip-reset-pose))
      (send *ri* :wait-interpolation)
      ;;
      (assert (send *nextage* :larm :move-end-pos #f(0 0 -60) :world))
      (send *ri* :angle-vector (send *nextage* :angle-vector) 5000)
      (send *ri* :wait-interpolation)
      (send *ri* :pre-grasp-needle :rarm)
      (ros::duration-sleep 5.0)  ;; TODO
      (send *ri* :start-grasp-needle :rarm)
      (ros::duration-sleep 1.0)  ;; TODO
      (read-line)
      (send *ri* :stop-grasp-needle :rarm)
      (ros::duration-sleep 1.0)  ;; TODO
      (send *ri* :angle-vector (send *nextage* :needle-manip-reset-pose))
      (send *ri* :wait-interpolation)
      )
    )
  (:pickup-and-insert-needle
    (&key no-sensor)
    (let (above-insert-coords insert-coords rod-coords needle-coords pickup-coords)
      ;; Initialize
      (send *ri* :stop-grasp-needle :rarm)
      (send *ri* :angle-vector (send *nextage* :needle-manip-reset-pose))
      (send *ri* :wait-interpolation)
      ;;
      (assert (send *nextage* :larm :move-end-pos #f(0 0 -60) :world))
      (send *ri* :angle-vector (send *nextage* :angle-vector) 5000)
      (send *ri* :wait-interpolation)
      (send *ri* :pre-grasp-needle :rarm)
      (ros::duration-sleep 1.0)  ;; TODO
      (send *ri* :start-grasp-needle :rarm)
      (ros::duration-sleep 1.0)  ;; TODO
      ;;
      (setq insert-coords (send sensor-coords- :copy-worldcoords))
      (send insert-coords :translate #f(0 -150 0) :local)
      (setq above-insert-coords (send insert-coords :copy-worldcoords))
      (send above-insert-coords :translate #f(0 0 60) :local)
      ;;
      (setq needle-coords (make-cascoords :coords (send sensor-coords- :copy-worldcoords)))
      (if (not no-sensor)
        (progn
          (ros::ros-info "Waiting for sensor data...")
          (ros::spin-once)
          (dotimes (i 2)  ;; First message may be about pre-grasp
            (setq rod-pose-msg- nil)
            (setq excel-name-msg- nil)
            (while (or (null rod-pose-msg-) (null excel-name-msg-))
              (unix::usleep 1000)
              (ros::spin-once)))
          (setq rod-coords (ros::tf-pose->coords (send rod-pose-msg- :pose)))
          (send needle-coords :rotate (car (car (send rod-coords :rpy-angle))) :x :local)
          (ros::ros-info "Before pickup:")
          (ros::ros-info "Excel name of used data: ~a" (send excel-name-msg- :data))
          (ros::ros-info "rod-pose-msg-:")
          (print-ros-msg rod-pose-msg-)
          (ros::ros-info "rod-coords: ~a" rod-coords)
          (ros::ros-info "needle-coords: ~a" needle-coords)
          ))
      (send (send *nextage* :larm :end-coords :parent) :assoc needle-coords)
      (setq pickup-coords (send needle-coords :copy-worldcoords))
      (send pickup-coords :translate #f(0 0 40) :local)
      (assert (send *nextage* :larm :inverse-kinematics pickup-coords :move-target needle-coords))
      (send *ri* :angle-vector (send *nextage* :angle-vector) 5000)
      (send *ri* :wait-interpolation)
      ;;
      (setq needle-coords (make-cascoords :coords (send sensor-coords- :copy-worldcoords)))
      (if (not no-sensor)
        (progn
          (ros::ros-info "Waiting for sensor data...")
          (ros::spin-once)
          (dotimes (i 2)  ;; First message may be about pre-grasp
            (setq rod-pose-msg- nil)
            (setq excel-name-msg- nil)
            (while (or (null rod-pose-msg-) (null excel-name-msg-))
              (unix::usleep 1000)
              (ros::spin-once)))
          (setq rod-coords (ros::tf-pose->coords (send rod-pose-msg- :pose)))
          (send needle-coords :rotate (car (car (send rod-coords :rpy-angle))) :x :local)
          (ros::ros-info "After pickup:")
          (ros::ros-info "Excel name of used data: ~a" (send excel-name-msg- :data))
          (ros::ros-info "rod-pose-msg-:")
          (print-ros-msg rod-pose-msg-)
          (ros::ros-info "rod-coords: ~a" rod-coords)
          (ros::ros-info "needle-coords: ~a" needle-coords)))
      (send (send *nextage* :larm :end-coords :parent) :assoc needle-coords)
      ;;
      (assert (send *nextage* :larm :inverse-kinematics above-insert-coords :move-target needle-coords))
      (send *ri* :angle-vector (send *nextage* :angle-vector) 5000)
      (send *ri* :wait-interpolation)
      ;;
      (assert (send *nextage* :larm :inverse-kinematics insert-coords :move-target needle-coords))
      (send *ri* :angle-vector (send *nextage* :angle-vector) 5000)
      (send *ri* :wait-interpolation)
      (send *ri* :stop-grasp-needle :rarm)
      (ros::duration-sleep 1.0)  ;; TODO
      ;;
      (assert (send *nextage* :larm :inverse-kinematics above-insert-coords :move-target needle-coords))
      (send *ri* :angle-vector (send *nextage* :angle-vector) 5000)
      (send *ri* :wait-interpolation)
      )
    )
  (:place-box ()
    (let (dirs)
      ;; Initialize
      (send *ri* :start-grasp-box :rarm)
      (send *nextage* :place-box-reset-pose)
      (assert (send *nextage* :larm :move-end-pos #f(0 0 -80) :world))
      (send *ri* :angle-vector (send *nextage* :angle-vector) 3000)
      (send *ri* :wait-interpolation)
      (ros::ros-info "Press Enter after sensor calibration")
      (read-line)
      (ros::ros-info "Start picking up")
      ;;
      (assert (send *nextage* :larm :move-end-pos #f(0 0 50) :world))
      (send *ri* :angle-vector (send *nextage* :angle-vector) 3000)
      (send *ri* :wait-interpolation)
      (ros::ros-info "Press Enter after recording is started")
      (read-line)
      (ros::ros-info "Start placing")
      ;;
      (assert (send *nextage* :larm :move-end-pos #f(0 0 -80) :world))
      (send *ri* :angle-vector (send *nextage* :angle-vector) 30000)
      (ros::spin-once)
      (setq fingertip-dir-msg- nil)
      (while (or (null fingertip-dir-msg-)
                 (< (/ (apply #'+ (mapcar #'(lambda (x) (cos (deg2rad x))) dirs))
                       (length dirs)) 0))
        (unix::usleep 1000)
        (ros::spin-once)
        (if fingertip-dir-msg-
          (setq dirs (coerce (send fingertip-dir-msg- :data) cons))))
      (ros::ros-info "Slipping is detected")
      (send *ri* :cancel-angle-vector)
      (send *ri* :stop-grasp-box :rarm :wait nil)
      (ros::duration-sleep 1.0)  ;; TODO
      (ros::spin-once)
      (ros::ros-info "Excel name of slip data: ~a" (send excel-name-msg- :data))
      ;;
      (ros::ros-info "Waiting for another sensor data...")
      (ros::spin-once)
      (setq fingertip-dir-msg- nil)
      (setq excel-name-msg- nil)
      (while (or (null fingertip-dir-msg-) (null excel-name-msg-))
        (unix::usleep 1000)
        (ros::spin-once))
      ;;
      (send *ri* :angle-vector (send *nextage* :place-box-reset-pose))
      (send *ri* :wait-interpolation)
      )
    )
  (:avoid-hot ()
    (let ()
      ;; Initialize
      (send *ri* :stop-grasp-hot :rarm)
      (send *ri* :angle-vector (send *nextage* :avoid-hot-reset-pose))
      (send *ri* :wait-interpolation)
      ;;
      (ros::ros-info "Start approaching")
      (assert (send *nextage* :larm :move-end-pos #f(0 0 -150) :world))
      (send *ri* :angle-vector (send *nextage* :angle-vector) 30000)
      (ros::spin-once)
      (setq fingertip-temp-msg- nil)
      (while (or (null fingertip-temp-msg-)
                 (every #'(lambda (x) (< x 45)) (send fingertip-temp-msg- :data)))
        (unix::usleep 1000)
        (ros::spin-once))
      (ros::ros-info "High temperature is detected")
      (send *ri* :cancel-angle-vector)
      (assert (send *nextage* :larm :move-end-pos #f(0 0 150) :world))
      (send *ri* :angle-vector (send *nextage* :angle-vector) 1500 nil 0 :min-time 0)
      (send *ri* :wait-interpolation)
      (ros::spin-once)
      (ros::ros-info "Excel name of hot data: ~a" (send excel-name-msg- :data))
      ;;
      (assert (send *nextage* :larm :move-end-pos #f(0 -80 0) :world))
      (send *ri* :angle-vector (send *nextage* :angle-vector) 3000)
      (send *ri* :wait-interpolation)
      (ros::ros-info "Waiting for sensor to be cooled...")
      (ros::spin-once)
      (setq fingertip-temp-msg- nil)
      (while (or (null fingertip-temp-msg-)
                 (some #'(lambda (x) (> x 42)) (send fingertip-temp-msg- :data)))
        (unix::usleep 1000)
        (ros::spin-once))
      (ros::ros-info "Sensor is cooled")
      ;;
      (ros::ros-info "Start approaching")
      (assert (send *nextage* :larm :move-end-pos #f(0 0 -150) :world))
      (send *ri* :angle-vector (send *nextage* :angle-vector) 30000)
      (ros::spin-once)
      (setq fingertip-temp-msg- nil)
      (while (or (null fingertip-temp-msg-)
                 (every #'(lambda (x) (< x 45)) (send fingertip-temp-msg- :data)))
        (unix::usleep 1000)
        (ros::spin-once))
      (send *ri* :cancel-angle-vector)
      (ros::ros-info "High temperature is detected")
      (send *ri* :cancel-angle-vector)
      (assert (send *nextage* :larm :move-end-pos #f(0 0 150) :world))
      (send *ri* :angle-vector (send *nextage* :angle-vector) 1500 nil 0 :min-time 0)
      (send *ri* :wait-interpolation)
      (ros::spin-once)
      (ros::ros-info "Excel name of hot data: ~a" (send excel-name-msg- :data))
      )
    )
  )

(defun demo-interface-init ()
  (nextage-ah-init)
  (unless (boundp '*ti*)
    (setq *ti* (instance demo-interface :init))))
