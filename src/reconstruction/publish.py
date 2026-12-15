"""Publish a newly prepared local result directory, tolerating brief Windows indexer locks."""
import os
from time import sleep


def publish_new(stage, destination):
    for attempt in range(6):
        if destination.exists():
            raise FileExistsError(destination)
        try:
            stage.rename(destination)
            return
        except PermissionError:
            if os.name != 'nt' or attempt==5:
                raise
            sleep(.06 * 2**attempt)
