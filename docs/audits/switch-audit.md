# Switch audit (11 Dec 2026): which safety-group switches could be retired

**This is a proposal only.** Nothing is removed until Nick approves. Script: `switch_audit.py` in this folder.

**Rule** (Claude's, for Nick to check). Retire a switch, keeping its default and deleting its old way, when all of
these hold:
- its default differs from its old way;
- it dates from e26 or earlier;
- it is used only in free roam;
- its own description names no pending decision.

**Result:** keep 164 switches; propose retiring 60.

**Proposed to retire (60):**
- `MIRLT_HANG_RECOVERY`, `MIRLT_TILT_RAISE`, `MIRLT_PITCH_SIGN`, `MIRLT_ROLL_SIGN`, `MIRLT_EDGE_NO_SPOT_TURN`
- `MIRLT_DOUBT_BOUND`, `MIRLT_RESCUE_FAIR`, `MIRLT_POSE_SET_BODY_FIRST`, `MIRLT_POSE_REFUSAL_HONOURED`, `MIRLT_ID_LIGHT`
- `MIRLT_JOINT_ID`, `MIRLT_PAIR_PART`, `MIRLT_TILT_FIRST`, `MIRLT_ID_DRIVE_CONE`, `MIRLT_HEADING_UNKNOWN_SAFE`
- `MIRLT_BACKOUT_ON_BOARD`, `MIRLT_DROP_MARKS`, `MIRLT_WHEELS_CHECK`, `MIRLT_ID_DRIVE_REFUSED`, `MIRLT_WD_STRETCH`
- `MIRLT_OUTBACK_INWARD`, `MIRLT_ID_PAUSE`, `MIRLT_CAMERA_CORRECT`, `MIRLT_RESEED_TURN`, `MIRLT_REJOIN_EVIDENCE`
- `MIRLT_ODO_LEARN_TRUST`, `MIRLT_MOTION_HEADING`, `MIRLT_START_EDGE`, `MIRLT_START_EDGE_MODE`, `MIRLT_MARK_UNC`
- `MIRLT_QUEUE_WATCH`, `MIRLT_PINNED_OBSTACLE`, `MIRLT_CONTACT_WATCH`, `MIRLT_SHAPE_PLAN`, `MIRLT_CONSISTENT_ESCAPE`
- `MIRLT_INWARD_TWO_HEADINGS`, `MIRLT_UNCONF_REVERSE`, `MIRLT_ID_GUARD`, `MIRLT_FW_ESCAPE`, `MIRLT_FW_FILTER_PARAMS`
- `MIRLT_STAND_UNC`, `MIRLT_LATE_FIX`, `MIRLT_STRAY_RETURN`, `MIRLT_HEADING_CONFIRM`, `MIRLT_HEADING_CLICKS`
- `MIRLT_ARC_SAVE_AT_END`, `MIRLT_WHEEL_OWNER`, `MIRLT_CURVE_LIVE`, `MIRLT_CURVE_FLASH_RESET`, `MIRLT_FIX_FORWARD`
- `MIRLT_REFIT`, `MIRLT_FRAMES_IN`, `MIRLT_LINK_PROCESS`, `MIRLT_ID_AUTHORITY`, `MIRLT_SMOOTH_CORRECT`
- `MIRLT_ROAM_SPEED`, `MIRLT_PLAN_ORDER`, `MIRLT_CREEP_RESERVED`, `MIRLT_OLD_FW`

**Caveat:** `MIRLT_STRAY_RETURN` and `MIRLT_HEADING_CLICKS` matter at the school table, so recheck them before retiring.
**Suggested approach:** retire in batches, with the full test suite run after each batch.
