#!/usr/bin/env python3
"""Where the navigation satellites are (gnss_orbits.json), for gnss.py: the mean orbital elements
of GPS, Galileo, BeiDou and GLONASS that CelesTrak publishes. Needs the internet, the simulator does not:

    python3 heli/gnss_orbits.py        writes the file anew

The satellites keep their orbits for years, but where one is along it drifts by degrees in months,
and some are moved or replaced: a file that is years old still gives a true-to-life sky, only not
today's.
"""
import json
import os
import re
import sys
import urllib.request

PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'gnss_orbits.json')
SOURCE = 'https://celestrak.org/NORAD/elements/gp.php?GROUP=%s&FORMAT=json'

# GSAT number -> ranging code, of the usable ones
# (https://www.gsc-europa.eu/system-service-status/constellation-information, 2027-01-01)
GALILEO = {101: 11, 102: 12, 103: 19, 203: 26, 206: 30, 207: 7, 208: 8, 211: 2, 212: 3, 213: 4, 214: 5, 215: 21,
           216: 25, 217: 27, 218: 31, 219: 36, 220: 13, 221: 15, 222: 33, 223: 34, 224: 10, 225: 29, 226: 23, 227: 6,
           232: 16, 233: 28, 234: 32}
# GLONASS number -> slot. The slots are 45 deg apart in three planes: the spares between them are left out
GLONASS = {'730': 1, '747': 2, '744': 3, '759': 4, '756': 5, '704K': 6, '745': 7, '703K': 8, '702K': 9, '709K': 10,
           '705K': 11, '758': 12, '721': 13, '752': 14, '757': 15, '761': 16, '751': 17, '754': 18, '707K': 19,
           '708K': 20, '755': 21, '706K': 22, '713K': 23, '760': 24}


def number(system, name):
    """The satellite's number in its system from its name at CelesTrak; None: not one to use."""
    found = re.search({'GPS': r'PRN (\d+)', 'GAL': r'GSAT0(\d+)', 'BDS': r'\(C(\d+)\)', 'GLO': r'\((\d+K?)\)'}[system], name)
    if not found:
        return None
    return {'GAL': lambda x: GALILEO.get(int(x)), 'GLO': GLONASS.get}.get(system, int)(found.group(1))


def fetch():
    rows = []
    for system, group in (('GPS', 'gps-ops'), ('GAL', 'galileo'), ('BDS', 'beidou'), ('GLO', 'glo-ops')):
        with urllib.request.urlopen(SOURCE % group, timeout=60) as answer:
            satellites = json.load(answer)
        found = {}
        for s in satellites:
            n = number(system, s['OBJECT_NAME'])
            if n:
                found[n] = [system, n, s['EPOCH'][:19], s['MEAN_MOTION'], s['ECCENTRICITY'], s['INCLINATION'],
                            s['RA_OF_ASC_NODE'], s['ARG_OF_PERICENTER'], s['MEAN_ANOMALY']]
        print('%s: %d of %d satellites' % (system, len(found), len(satellites)))
        rows += [found[n] for n in sorted(found)]
    return rows


def main():
    rows = fetch()
    if len(rows) < 80:
        sys.exit('too few satellites: the file stays as it is')
    with open(PATH, 'w', newline='\n') as f:
        f.write('{\n  "about": "Mean orbital elements from celestrak.org (gnss_orbits.py): system, number, epoch (UTC), '
                'revolutions per day, eccentricity, then in deg inclination, ascending node, argument of perigee, mean anomaly",\n'
                '  "satellites": [\n%s\n  ]\n}\n' % ',\n'.join('    ' + json.dumps(r) for r in rows))


if __name__ == '__main__':
    main()
