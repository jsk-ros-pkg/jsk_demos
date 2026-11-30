#!/usr/bin/env roseus

(ros::roseus "robot_main")

(load "package://oe_skin_demos/euslisp/lib/demo-interface.l")

(defun demo-init ()
  (demo-interface-init)
  (send *ti* :setup-sensor-coords)
  (objects (list *nextage*))
  t)

(defun needle-manip-init ()
  (demo-init)
  (send *ri* :stop-grasp-needle :rarm)
  (send *ri* :angle-vector (send *nextage* :needle-manip-reset-pose))
  (send *ri* :wait-interpolation)
  t)

(defun place-box-init ()
  (demo-init)
  (send *ri* :start-grasp-box :rarm)
  (send *ri* :angle-vector (send *nextage* :place-box-reset-pose))
  (send *ri* :wait-interpolation)
  t)

(defun avoid-hot-init ()
  (demo-init)
  (send *ri* :stop-grasp-hot :rarm)
  (send *ri* :angle-vector (send *nextage* :avoid-hot-reset-pose))
  (send *ri* :wait-interpolation)
  t)

(warn "~% Commands ~%")
(warn "(needle-manip-init) : Initialize *ti* and setup for needle manip demo~%")
(warn "(send *ti* :check-grasp-needle) : Prepare for needle manip demo~%")
(warn "(send *ti* :pickup-and-insert-needle) : Execute needle manip demo~%")
(warn "(place-box-init) : Initialize *ti* and setup for place box demo~%")
(warn "(send *ti* :place-box) : Execute place box demo~%")
(warn "(avoid-hot-init) : Initialize *ti* and setup for avoid hot demo~%")
(warn "(send *ti* :avoid-hot) : Execute avoid hot demo~%~%")
