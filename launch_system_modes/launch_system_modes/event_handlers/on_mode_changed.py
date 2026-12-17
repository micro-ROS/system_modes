# Copyright 2021 Robert Bosch GmbH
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

"""Module for OnModeChanged class."""

from typing import Callable
from typing import Iterable
from typing import Optional
from typing import Text
from typing import Union

from launch.event import Event
from launch.event_handler import EventHandler
from launch.launch_description_entity import LaunchDescriptionEntity
import launch.logging
from launch.some_substitutions_type import SomeSubstitutionsType

from ..actions import SystemPart
from ..events import ModeChanged

_logger = launch.logging.get_logger(__name__)


class OnModeChanged(EventHandler):
    """Convenience class for handling a mode change of a system part."""

    def __init__(
        self,
        *,
        entities: Union[LaunchDescriptionEntity, Iterable[LaunchDescriptionEntity]],
        target_system_part: SystemPart = None,
        goal_mode: Optional[SomeSubstitutionsType] = None,
        matcher: Optional[Callable[[Event], bool]] = None,
        **kwargs
    ) -> None:
        """
        Create an OnModeChanged event handler.

        There are several matching options, each of which is compared with the
        event and must match it to have the handler handle the event.
        Passing None for any of them will prevent that matching option from
        being considered (and therefore not required) when matching the event.
        If matcher is given, the other conditions are not considered.
        """
        if not isinstance(target_system_part, (SystemPart, type(None))):
            raise RuntimeError("OnModeChanged requires a 'SystemPart' action as the target")
        # Handle optional matcher argument.
        self.__custom_matcher = matcher
        if self.__custom_matcher is None:
            self.__custom_matcher = (
                lambda event: (
                    isinstance(event, ModeChanged) and (
                        target_system_part is None or
                        event.action == target_system_part
                    ) and (event.goal_mode == goal_mode)
                )
            )
        # Call parent init.
        super().__init__(
            matcher=self.__custom_matcher,
            entities=entities,
            **kwargs
        )
        self.__goal_mode = goal_mode
        self.__target_system_part = target_system_part
        _logger.debug('OnModeChanged event handler initialized for part "'
                      + self.__target_system_part.get_name()
                      + '" and mode: ' + self.__goal_mode)

    @property
    def handler_description(self) -> Text:
        """Return the string description of the handler."""
        return '<actions>'

    @property
    def matcher_description(self):
        """Return the string description of the matcher."""
        if self.__target_system_part is None:
            return 'event == ModeChanged'
        return 'event == ModeChanged and event.action == LifecycleNode({})'.format(
            hex(id(self.__target_system_part))
        )
