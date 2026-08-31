#!/bin/bash

#set -e

docker compose run --name ros2_humble --rm --service-ports robotics_service bash
