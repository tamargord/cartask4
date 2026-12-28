import unittest
from unittest.mock import Mock
from src.web.sharing import GuestAccess
from src.web.__main__ import Race


class GuestTests(unittest.TestCase):
    def test_control_and_revoke(self):
        race = Race(False)
        access = GuestAccess(race,True)
        try:
            data = access.action('/start','browser',1,dict(algorithm='pd',top=100))
            self.assertTrue(data['guest'] and data['active'])
            self.assertIsNone(data['limit'])
            self.assertEqual(race.cfg.algorithm,'dashes')
            self.assertNotEqual(race.cfg.top,100)
        finally:
            access.revoke()
        race.worker.join(4)
        self.assertFalse(race.run)
        with self.assertRaises(ValueError):
            access.action('/state','browser',1,{})

    def test_watch_only(self):
        race = Race(False)
        guest = GuestAccess(race,False)
        for path in ['/history','/download','/pair','/start','/leave','/stop','/share']:
            with self.assertRaises(ValueError):
                guest.action(path,'browser',1,{})
        self.assertFalse(guest.action('/state','browser',1,{})['control'])
