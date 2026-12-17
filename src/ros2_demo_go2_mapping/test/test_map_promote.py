"""map_promote 的行为清单：正式地图的状态识别、转正、回退、列出。

目录约定（maps_dir 指 maps/）：
  maps_dir/<名字>.pgm + .yaml                  正式地图
  maps_dir/candidates/<时间戳>/<名字>.pgm+.yaml 候选地图
  maps_dir/backup/<时间戳>/<名字>.pgm+.yaml     被替换下来的旧正式地图
"""
import pytest

from ros2_demo_go2_mapping import map_promote

NAME = 'factory_20x15'
STAMP = '20261213_100000'


def write_pair(directory, tag):
    """在 directory 下写一对地图文件，两个文件里都带上 tag 方便断言。"""
    directory.mkdir(parents=True, exist_ok=True)
    (directory / f'{NAME}.pgm').write_text(f'PGM-{tag}\n')
    (directory / f'{NAME}.yaml').write_text(
        f'image: {NAME}.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n# tag={tag}\n')
    return directory


def tag_of(path):
    """读出 write_pair 写进去的 tag：pgm 是 `PGM-<tag>`，yaml 最后一行是 `# tag=<tag>`。"""
    last_line = path.read_text().splitlines()[-1]
    return last_line.split('tag=')[1] if 'tag=' in last_line else last_line.replace('PGM-', '')


def official(maps_dir):
    return maps_dir / f'{NAME}.pgm', maps_dir / f'{NAME}.yaml'


# --------------------------------------------------------------------------
# 状态识别
# --------------------------------------------------------------------------
def test_state_is_none_when_no_official_map(tmp_path):
    assert map_promote.map_state(tmp_path, NAME) == 'NONE'


def test_state_is_pair_when_both_files_exist(tmp_path):
    write_pair(tmp_path, 'old')
    assert map_promote.map_state(tmp_path, NAME) == 'PAIR'


@pytest.mark.parametrize('suffix', ['pgm', 'yaml'])
def test_state_is_broken_when_only_one_file(tmp_path, suffix):
    write_pair(tmp_path, 'old')
    keep = 0 if suffix == 'yaml' else 1
    official(tmp_path)[1 - keep].unlink()
    assert map_promote.map_state(tmp_path, NAME) == 'BROKEN'


# --------------------------------------------------------------------------
# 转正
# --------------------------------------------------------------------------
def test_promote_first_time_copies_candidate_to_official(tmp_path):
    write_pair(tmp_path / 'candidates' / STAMP, 'new')

    result = map_promote.promote(tmp_path, NAME, STAMP)

    assert result.ok, result.message
    assert tag_of(official(tmp_path)[0]) == 'new'
    assert tag_of(official(tmp_path)[1]) == 'new'
    # 首次建图没有旧图，不应该产生 backup 目录
    assert not (tmp_path / 'backup').exists()
    assert (tmp_path / 'candidates' / STAMP / f'{NAME}.pgm').is_file()


def test_promote_backs_up_previous_official_map(tmp_path):
    write_pair(tmp_path, 'old')
    write_pair(tmp_path / 'candidates' / STAMP, 'new')

    result = map_promote.promote(tmp_path, NAME, STAMP)

    assert result.ok, result.message
    backup = tmp_path / 'backup' / STAMP
    assert tag_of(backup / f'{NAME}.pgm') == 'old'
    assert tag_of(backup / f'{NAME}.yaml') == 'old'
    assert tag_of(official(tmp_path)[0]) == 'new'


def test_promote_refuses_when_official_pair_is_broken(tmp_path):
    (tmp_path / f'{NAME}.pgm').write_text(f'PGM-lone\n')
    write_pair(tmp_path / 'candidates' / STAMP, 'new')

    result = map_promote.promote(tmp_path, NAME, STAMP)

    assert not result.ok
    assert 'BROKEN' in result.message
    assert tag_of(tmp_path / f'{NAME}.pgm') == 'lone'
    assert not official(tmp_path)[1].exists()


def test_promote_refuses_when_candidate_does_not_exist(tmp_path):
    write_pair(tmp_path, 'old')

    result = map_promote.promote(tmp_path, NAME, '20990101_000000')

    assert not result.ok
    assert tag_of(official(tmp_path)[0]) == 'old'


def test_promote_refuses_candidate_whose_yaml_points_to_another_image(tmp_path):
    # map_saver_cli 把保存时的文件名写进 image:；改过名的候选，YAML 和 pgm 对不上
    candidate = write_pair(tmp_path / 'candidates' / STAMP, 'new')
    (candidate / f'{NAME}.yaml').write_text('image: factory_old.pgm\n')

    result = map_promote.promote(tmp_path, NAME, STAMP)

    assert not result.ok
    assert 'image' in result.message


def test_promote_refuses_to_promote_same_candidate_twice(tmp_path):
    write_pair(tmp_path, 'old')
    write_pair(tmp_path / 'candidates' / STAMP, 'new')
    assert map_promote.promote(tmp_path, NAME, STAMP).ok

    second = map_promote.promote(tmp_path, NAME, STAMP)

    assert not second.ok
    # 第一次转正时备份的旧图不能被第二次覆盖
    assert tag_of(tmp_path / 'backup' / STAMP / f'{NAME}.pgm') == 'old'


# --------------------------------------------------------------------------
# 回退
# --------------------------------------------------------------------------
def test_rollback_restores_backup_over_official(tmp_path):
    write_pair(tmp_path / 'backup' / STAMP, 'old')
    write_pair(tmp_path, 'new')

    result = map_promote.rollback(tmp_path, NAME, STAMP)

    assert result.ok, result.message
    assert tag_of(official(tmp_path)[0]) == 'old'
    assert tag_of(official(tmp_path)[1]) == 'old'


def test_rollback_refuses_when_backup_does_not_exist(tmp_path):
    write_pair(tmp_path, 'new')

    result = map_promote.rollback(tmp_path, NAME, '20990101_000000')

    assert not result.ok
    assert tag_of(official(tmp_path)[0]) == 'new'


# --------------------------------------------------------------------------
# 列出
# --------------------------------------------------------------------------
def test_newest_candidate_is_the_latest_stamp_with_a_complete_pair(tmp_path):
    write_pair(tmp_path / 'candidates' / '20261213_090000', 'a')
    write_pair(tmp_path / 'candidates' / '20261213_100000', 'b')
    # 落单的候选目录不算
    lonely = tmp_path / 'candidates' / '20261213_110000'
    lonely.mkdir(parents=True)
    (lonely / f'{NAME}.pgm').write_text('PGM-c\n')

    assert map_promote.newest_candidate(tmp_path) == '20261213_100000'


def test_newest_candidate_is_none_without_candidates(tmp_path):
    assert map_promote.newest_candidate(tmp_path) is None


def test_cli_list_prints_state_and_returns_zero(tmp_path, capsys):
    write_pair(tmp_path, 'old')
    write_pair(tmp_path / 'candidates' / STAMP, 'new')

    code = map_promote.main(['list', '--maps-dir', str(tmp_path)])

    assert code == 0
    out = capsys.readouterr().out
    assert 'PAIR' in out
    assert STAMP in out


def test_cli_promote_writes_official_map(tmp_path):
    write_pair(tmp_path / 'candidates' / STAMP, 'new')

    code = map_promote.main(
        ['promote', '--maps-dir', str(tmp_path), '--candidate', STAMP])

    assert code == 0
    assert tag_of(official(tmp_path)[0]) == 'new'


def test_cli_promote_without_stamp_takes_the_newest_candidate(tmp_path):
    write_pair(tmp_path, 'old')
    write_pair(tmp_path / 'candidates' / '20261213_090000', 'older')
    write_pair(tmp_path / 'candidates' / STAMP, 'newest')

    code = map_promote.main(['promote', '--maps-dir', str(tmp_path)])

    assert code == 0
    assert tag_of(official(tmp_path)[0]) == 'newest'
    assert tag_of(tmp_path / 'backup' / STAMP / f'{NAME}.pgm') == 'old'


def test_cli_promote_without_any_candidate_is_refused(tmp_path):
    write_pair(tmp_path, 'old')

    code = map_promote.main(['promote', '--maps-dir', str(tmp_path)])

    assert code == 1
    assert tag_of(official(tmp_path)[0]) == 'old'
