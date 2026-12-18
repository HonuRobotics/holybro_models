# Copyright 2026 Honu Robotics
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

project = 'Holybro Models'
copyright = 'Honu Robotics'  # noqa: A001 Sphinx requires this name
html_show_sphinx = False
author = 'Honu Robotics'

extensions = ['sphinx_honu']
honu_github = ('HonuRobotics', 'holybro_models')

# Anchors for headings down to ###, so a page can link to a section
# (`page.md#section-title`) in a way GitHub renders too.
myst_heading_anchors = 3

# Old paths of pages moved in the documentation refactor (docs/reference/design/documentation/design.md
# in gz-maritime), so published links keep working. Entries for later moves
# are optional while the project is in active development.
redirects = {
    'getting-started/ardupilot-first-flight': 'https://honurobotics.github.io/gz-maritime/lyrical/tutorials/autopilot/x500-ardupilot.html',
    'getting-started/ardupilot-setup': 'https://honurobotics.github.io/gz-maritime/lyrical/tutorials/autopilot/ardupilot-setup.html',
    'getting-started/autopilots': 'https://honurobotics.github.io/gz-maritime/lyrical/tutorials/autopilot/x500-px4-or-ardupilot.html',
    'getting-started/first-simulation': 'https://honurobotics.github.io/gz-maritime/lyrical/tutorials/first-simulation.html',
    'getting-started/index': 'https://honurobotics.github.io/gz-maritime/lyrical/tutorials/index.html',
    'getting-started/installation': 'https://honurobotics.github.io/gz-maritime/lyrical/tutorials/setup.html',
    'getting-started/px4-first-flight': 'https://honurobotics.github.io/gz-maritime/lyrical/tutorials/autopilot/x500-px4.html',
    'getting-started/px4-setup': 'https://honurobotics.github.io/gz-maritime/lyrical/tutorials/autopilot/px4-setup.html',
    'getting-started/requirements': 'https://honurobotics.github.io/gz-maritime/lyrical/tutorials/setup.html',
    'how-to/ardupilot-launch': 'https://honurobotics.github.io/gz-maritime/lyrical/how-to/ardupilot-launch.html',
    'how-to/ardupilot-mission': 'https://honurobotics.github.io/gz-maritime/lyrical/tutorials/autopilot/mission-x500-ardupilot.html',
    'how-to/px4-mission': 'https://honurobotics.github.io/gz-maritime/lyrical/tutorials/autopilot/mission-x500-px4.html',
    'project/ardupilot-sitl-spec': '../design/ardupilot-sitl-spec.html',
    'project/index': '../contributing/index.html',
    'project/px4-sitl-spec': '../design/px4-sitl-spec.html',
    'vehicles/x500/visual_asset_commission': '../../design/x500-visual-asset-commission.html',
}
