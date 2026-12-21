import sys

commands={'control':'step12','imu':'step11','drive':'step10_6d','planar':'step10','workspace':'workspace','jacobian':'step7','statics':'stance','swing':'step8','gait':'step9'}
module=commands[sys.argv.pop(1)] if len(sys.argv)>1 and sys.argv[1] in commands else 'step13'
raise SystemExit(__import__(module).main())
