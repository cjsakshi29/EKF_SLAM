import pygame
import sys
import math

from config import *
from robot import Robot
from ekf import EKFSLAM
from navigation import Bug2
from sensor import sense_landmarks, obstacle_ahead
from utils import wrap_angle, world_to_screen

# -------------------------------------------------
# INITIALIZATION
# -------------------------------------------------
pygame.init()
screen = pygame.display.set_mode((SCREEN_W, SCREEN_H))
pygame.display.set_caption("EKF-SLAM with Bug-2 Navigation")
clock = pygame.time.Clock()
font = pygame.font.SysFont(None, 20)

# True robot (ground truth)
robot = Robot(5.0, 4.0, 0.0)

# EKF SLAM
ekf = EKFSLAM()

# Navigation
navigator = Bug2()

goal_index = 0

# -------------------------------------------------
# MAIN LOOP
# -------------------------------------------------
while True:
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            pygame.quit()
            sys.exit()

    # ---------------------------------------------
    # NAVIGATION & CONTROL
    # ---------------------------------------------
    current_goal = GOALS[goal_index]

    obstacle = obstacle_ahead(
        robot.state(),
        LANDMARKS,
        SAFE_DIST
    )

    v, w = navigator.compute(
        robot.state(),
        current_goal,
        obstacle
    )

    # ---------------------------------------------
    # TRUE ROBOT MOTION
    # ---------------------------------------------
    robot.step(v, w, DT)

    # ---------------------------------------------
    # EKF PREDICTION
    # ---------------------------------------------
    ekf.predict((v, w), DT)

    # ---------------------------------------------
    # GOAL CHECK
    # ---------------------------------------------
    gx, gy = current_goal
    if math.hypot(robot.x - gx, robot.y - gy) < 0.3:
        if goal_index < len(GOALS) - 1:
            goal_index += 1

    # ---------------------------------------------
    # SENSOR UPDATE (CAMERA)
    # ---------------------------------------------
    measurements = sense_landmarks(robot.state(), LANDMARKS)

    for lm_id, r, b in measurements:
        if lm_id not in ekf.landmark_map:
            ekf.add_landmark(lm_id, LANDMARKS[lm_id])
        ekf.update(lm_id, (r, b))

    # ---------------------------------------------
    # RENDERING
    # ---------------------------------------------
    screen.fill((20, 20, 20))

    # LEFT WORLD PANEL
    ox, oy = 20, 20
    world_w = ROOM_W * SCALE
    world_h = ROOM_H * SCALE

    pygame.draw.rect(
        screen, (255, 255, 255),
        (ox, oy, world_w, world_h), 2
    )

    # ---------------------------------------------
    # DRAW OBSTACLES
    # ---------------------------------------------
    # Pillar
    pygame.draw.circle(
        screen, (180, 180, 180),
        world_to_screen(4, 3, ox, oy, SCALE, ROOM_H),
        int(0.15 * SCALE)
    )

    # Table corner (L-shape)
    tx, ty = world_to_screen(8, 5, ox, oy, SCALE, ROOM_H)
    pygame.draw.line(screen, (180, 180, 180), (tx, ty), (tx + 30, ty), 3)
    pygame.draw.line(screen, (180, 180, 180), (tx, ty), (tx, ty - 30), 3)

    # Cabinet edge
    cx, cy = world_to_screen(2, 7, ox, oy, SCALE, ROOM_H)
    pygame.draw.line(screen, (180, 180, 180), (cx - 20, cy), (cx + 20, cy), 3)

    # ---------------------------------------------
    # DRAW GOALS
    # ---------------------------------------------
    for i, (gx, gy) in enumerate(GOALS):
        color = (0, 255, 0) if i < goal_index else (200, 200, 200)
        pygame.draw.circle(
            screen, color,
            world_to_screen(gx, gy, ox, oy, SCALE, ROOM_H),
            8, 2
        )
        label = font.render(GOAL_NAMES[i], True, (255, 255, 255))
        screen.blit(
            label,
            world_to_screen(gx + 0.1, gy + 0.1, ox, oy, SCALE, ROOM_H)
        )

    # ---------------------------------------------
    # DRAW PATHS
    # ---------------------------------------------
    for p in robot.path[-400:]:
        pygame.draw.circle(
            screen, (0, 150, 255),
            world_to_screen(p[0], p[1], ox, oy, SCALE, ROOM_H),
            2
        )

    for p in ekf.path[-400:]:
        pygame.draw.circle(
            screen, (255, 0, 0),
            world_to_screen(p[0], p[1], ox, oy, SCALE, ROOM_H),
            2
        )

    # ---------------------------------------------
    # DRAW ROBOTS
    # ---------------------------------------------
    pygame.draw.circle(
    screen, (0, 255, 0),
    world_to_screen(robot.x, robot.y, ox, oy, SCALE, ROOM_H),
    int(0.20 * SCALE)
    )

    pygame.draw.circle(
        screen, (255, 0, 0),
        world_to_screen(ekf.mu[0], ekf.mu[1], ox, oy, SCALE, ROOM_H),
        int(0.20 * SCALE)
    )


    # ---------------------------------------------
    # CAMERA FOV
    # ---------------------------------------------
    rx, ry = world_to_screen(robot.x, robot.y, ox, oy, SCALE, ROOM_H)

    left_ray = (
        robot.x + MAX_RANGE * math.cos(robot.theta + FOV / 2),
        robot.y + MAX_RANGE * math.sin(robot.theta + FOV / 2)
    )
    right_ray = (
        robot.x + MAX_RANGE * math.cos(robot.theta - FOV / 2),
        robot.y + MAX_RANGE * math.sin(robot.theta - FOV / 2)
    )

    p2 = world_to_screen(left_ray[0], left_ray[1], ox, oy, SCALE, ROOM_H)
    p3 = world_to_screen(right_ray[0], right_ray[1], ox, oy, SCALE, ROOM_H)

    pygame.draw.polygon(
        screen, (255, 255, 0),
        [(rx, ry), p2, p3], 1
    )

    # ---------------------------------------------
    # RIGHT TOP: EKF BELIEF MAP
    # ---------------------------------------------
    map_x, map_y = 760, 20
    map_w, map_h = 400, 300

    pygame.draw.rect(
        screen, (255, 255, 255),
        (map_x, map_y, map_w, map_h), 2
    )

    # EKF robot in belief map
    pygame.draw.circle(
        screen, (255, 0, 0),
        world_to_screen(
            ekf.mu[0], ekf.mu[1],
            map_x + 20, map_y + 20,
            SCALE * 0.5, ROOM_H
        ),
        6
    )

    # EKF landmarks
    for lx, ly in ekf.landmark_map.values():
        pygame.draw.circle(
            screen, (255, 255, 0),
            world_to_screen(
                lx, ly,
                map_x + 20, map_y + 20,
                SCALE * 0.5, ROOM_H
            ),
            5
        )

    # ---------------------------------------------
    # RIGHT BOTTOM: INFO PANEL
    # ---------------------------------------------
    info_x, info_y = 760, 350
    info_w, info_h = 400, 300

    pygame.draw.rect(
        screen, (255, 255, 255),
        (info_x, info_y, info_w, info_h), 2
    )

    info_lines = [
    "NUMERICAL READINGS",
    "",
    f"True x : {robot.x:.2f}  "
    f"True y : {robot.y:.2f}  "
    f"True θ : {robot.theta:.2f}",
    f"v      : {v:.2f}",
    f"ω      : {w:.2f}",
    "",
    f"EKF x  : {ekf.mu[0]:.2f}  "
    f"EKF y  : {ekf.mu[1]:.2f}  "
    f"EKF θ  : {ekf.mu[2]:.2f}",
    "",
    f"Error  : {math.hypot(robot.x - ekf.mu[0], robot.y - ekf.mu[1]):.2f}",
    f"Goal   : {GOAL_NAMES[goal_index]}",
    f"Mode   : {navigator.mode}"
]


    for i, txt in enumerate(info_lines):
        screen.blit(
            font.render(txt, True, (255, 255, 255)),
            (info_x + 10, info_y + 10 + i * 25)
        )

    pygame.display.flip()
    clock.tick(30)
