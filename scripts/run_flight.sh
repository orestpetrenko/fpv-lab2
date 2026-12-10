#!/bin/bash
# Запуск алгоритму польоту до цілі (симуляція має працювати)
source ~/fpv_labs/scripts/env.sh
mkdir -p ~/fpv_labs/logs
ros2 run fpv_lab2 flight_test 2>&1 | tee ~/fpv_labs/logs/flight_$(date +%Y%m%d_%H%M%S).log
