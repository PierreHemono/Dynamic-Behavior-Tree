; RESTORE - Stochastic V1 - S2 - Righty (m0)
; Bus bar extraction and placement
; SG gripper initially mounted

(define (domain domainRESTORE)

  (:requirements
    :strips
    :typing
    :durative-actions
    :negative-preconditions
    :fluents
  )

  (:types
    machine
    tool_1
    tool_2
    location
    operation
    execution_mode
  )

  (:constants
    tr2 - tool_2  ; SG
    pick_little_j0_9 - operation
  )

  (:predicates

    ;; =============================
    ;; Machine capabilities
    ;; =============================
    (can_operate ?m - machine ?op - operation)
    (camera_operation ?op - operation)

    ;; =============================
    ;; Operation execution mode
    ;; =============================
    (pick_mode ?m - machine
               ?op - operation
               ?mode - execution_mode)

    ;; =============================
    ;; Camera inspection
    ;; =============================
    (control_done ?op - operation)

    ;; =============================
    ;; Physical state of the part
    ;; =============================
    (piece-free ?op - operation)
    (piece-blocked ?op - operation)

    ;; =============================
    ;; Failure diagnosis
    ;; =============================
    (blocking_bus_bar_detected ?op - operation)

    ;; =============================
    ;; Recovery status
    ;; =============================
    (recovery_bus_bar_done ?op - operation)

    ;; =============================
    ;; Tool locations and equipment
    ;; =============================
    (tool1a-at ?t - tool_1 ?l - location)
    (tool2-at ?t - tool_2 ?l - location)
    (connected ?m - machine ?l - location)
    (tool1a-equipped ?m - machine ?t - tool_1)
    (tool2-equipped ?m - machine ?t - tool_2)

    ;; =============================
    ;; JOBS M0
    ;; =============================
    (camera_j0_0_m0_t7_done ?m - machine)
    (pick_little_j0_9_done ?m - machine)
    (place_little_j0_9_done ?m - machine)
  )

  ;; =============================
  ;; Execution mode durations
  ;; =============================

  (:functions
    (pick_duration ?mode - execution_mode)
  )

  ;; ==== M0 ====

  ;; =============================
  ;; Camera acquisition
  ;; =============================

  (:durative-action camera_j0_0_m0_t7

    :parameters (?m - machine ?op - operation)

    :duration (= ?duration 5)

    :condition (and
      (at start (can_operate ?m ?op))
      (at start (camera_operation ?op))
    )

    :effect (at end (camera_j0_0_m0_t7_done ?m))
  )

  ;; =============================
  ;; Bus bar extraction
  ;; Nominal or stochastic recovery
  ;; =============================

  (:durative-action pick_little_j0_9

    :parameters (?m - machine ?mode - execution_mode)

    :duration (= ?duration (pick_duration ?mode))

    :condition (and
      (at start (camera_j0_0_m0_t7_done ?m))
      (at start (can_operate ?m pick_little_j0_9))
      (at start (tool2-equipped ?m tr2))
      (at start (pick_mode ?m pick_little_j0_9 ?mode))
    )

    :effect (at end (pick_little_j0_9_done ?m))
  )

  ;; =============================
  ;; Bus bar placement
  ;; =============================

  (:durative-action place_little_j0_9

    :parameters (?m - machine)

    :duration (= ?duration 3)

    :condition (at start (pick_little_j0_9_done ?m))

    :effect (at end (place_little_j0_9_done ?m))
  )
)