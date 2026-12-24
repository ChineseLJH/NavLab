"""Reuse the pinned Point-LIO node's local map operations without its ROS main."""
from pathlib import Path
import sys

source, output = map(Path, sys.argv[1:])
text = source.read_text()


def section(start, end):
    first = text.index(start)
    return text[first:text.index(end, first)]


output.write_text(section('int points_cache_size =', 'void standard_pcl_cbk') +
                  section('void map_incremental()', 'void publish_init_kdtree'))
