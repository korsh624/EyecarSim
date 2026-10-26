import os
import sys
import unittest
from unittest.mock import patch

import pygame as pg

from eyecar_sim.navigation import Navigator


class NavigationUITests(unittest.TestCase):
    def test_click_selects_goal_and_starts_driving(self):
        from eyecar_sim.__main__ import main
        frames = 0
        updates = []
        real_update = Navigator.update
        def record(nav,sim,robot,dt):
            updates.append(nav.active)
            real_update(nav,sim,robot,dt)
        def events():
            nonlocal frames
            frames += 1
            if frames==1:
                return [pg.event.Event(pg.KEYDOWN,key=pg.K_g),
                        pg.event.Event(pg.MOUSEBUTTONDOWN,button=1,pos=(774,310))]
            if frames==50:
                return [pg.event.Event(pg.KEYDOWN,key=pg.K_BACKSPACE)]
            if frames==51: return [pg.event.Event(pg.QUIT)]
            return []
        with patch.dict(os.environ,{'SDL_VIDEODRIVER':'dummy'}), \
             patch.object(sys,'argv',['eyecar_sim']), \
             patch.object(pg.event,'get',side_effect=events), \
             patch.object(Navigator,'update',record):
            main()
        self.assertTrue(updates,'Click did not start the navigation controller')
        self.assertTrue(all(updates))


if __name__ == '__main__': unittest.main()
