; RESTORE - Stochastic V1 - S2 - Righty (m0)

;;; ============================
;;; PROBLEM 2
;;; Failed bus bar extraction
;;; Camera acquisition completed
;;; SG gripper mounted on Righty
;;; Failure of pick_little_j0_9
;;; Bus bar blockage confirmed
;;; Stochastic recovery enabled
;;; ============================

(define (problem problemRESTORE)
  (:domain domainRESTORE)

  (:objects

    ;; Machines
    m0 - machine

    ;; Locations
    loc_tool_m0 - location

    ;; Tools
    tr1 - tool_1  ; GR
    ;; tr2 (SG) is declared in the domain.

    ;; M0 operations
    ;; pick_little_j0_9 is declared in the domain.
    camera_j0_0_m0_t7
    place_little_j0_9
    - operation

    ;; Execution modes
    nominal
    stochastic_recovery
    - execution_mode
  )

  (:init

    ;; Machine connection
    (connected m0 loc_tool_m0)

    ;; Current tool configuration
    (tool1a-at tr1 loc_tool_m0)
    (tool2-equipped m0 tr2)

    ;; M0 capabilities
    (camera_operation camera_j0_0_m0_t7)
    (can_operate m0 camera_j0_0_m0_t7)
    (can_operate m0 pick_little_j0_9)

    ;; Estimated execution durations
    (= (pick_duration nominal) 3)
    (= (pick_duration stochastic_recovery) 5)

    ;; Completed operations
    (camera_j0_0_m0_t7_done m0)

    ;; Blocked part
    (piece-blocked pick_little_j0_9)

    ;; Camera inspection completed
    (control_done pick_little_j0_9)

    ;; Failure diagnosis
    (blocking_bus_bar_detected pick_little_j0_9)

    ;; Stochastic recovery execution mode
    (pick_mode m0 pick_little_j0_9 stochastic_recovery)
  )

  (:goal
    (and
      (place_little_j0_9_done m0)
    )
  )
)