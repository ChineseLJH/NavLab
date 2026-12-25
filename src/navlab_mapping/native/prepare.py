"""Generate offline translation units from the pinned upstream sources."""
from pathlib import Path
import re
import sys

upstream = Path(__file__).resolve().parents[2] / 'third_party'
output = Path(sys.argv[1])
output.mkdir(exist_ok=True)


def replace(text, old, new):
    if text.count(old) != 1:
        raise RuntimeError(f'Unexpected upstream source near {old!r}')
    return text.replace(old, new)


def hba():
    for name in ('source/hba.cpp', 'include/ba.hpp', 'include/hba.hpp', 'include/mypcl.hpp'):
        src = (upstream / 'HBA' / name).read_text()
        src = re.sub(r'^#include <(?:ros|\w+_msgs|tf|pcl_conversions)/.*$', '', src, flags=re.M)
        src = src.replace('ros::Time::now().toSec()', 'elapsed()')
        if name.endswith('.cpp'):
            start = src.index('ros::init(')
            end = src.index('HBA hba(', start)
            src = src[:start] + '''if (argc != 4) return 2;
  int total_layer_num = std::stoi(argv[2]), thread_num = std::stoi(argv[3]);
  std::string data_path = std::string(argv[1]) + "/";
  ''' + src[end:]
            src = '''#include <chrono>
#include <unistd.h>
#include <pcl/common/transforms.h>
double elapsed() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}
''' + src
        if name.endswith('mypcl.hpp'):
            # Check extraction before appending a pose. Preserve the input world frame.
            src = replace(src, 'file >> tx >> ty >> tz >> w >> x >> y >> z;',
                          'if (!(file >> tx >> ty >> tz >> w >> x >> y >> z)) break;')
            src = src[:src.index('      pose_vec[i].t << q0')] + '      file << std::setprecision(17);\n' + src[src.index('      file << pose_vec[i].t(0)'):]
            src = replace(src, 'pcl::io::loadPCDFile(filePath + prefix + ss.str() + ".pcd", *pc);',
                          'if (pcl::io::loadPCDFile(filePath + prefix + ss.str() + ".pcd", *pc) < 0 || pc->empty()) throw std::runtime_error("Invalid HBA cloud");')
        (output / Path(name).name).write_text(src)


hba()
