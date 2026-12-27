"""Hand-written correct trees. For tests, simulator checks and as base of the seeded defects. Never shown to the VLM."""
from .tasks import INTRUSION, KEEP, LEFT, RIGHT, SORT


def _cube(only, box, rec, via=('', ''), hand='{t}'):
    pose = f'<BoxPose box="{box}" pose="{{t}}"/>' if hand == '{t}' else ''
    f = f'only="{only}" ' if only else ''
    return f'''<KeepRunningUntilFailure name="each_cube_for_{box}">
  <Sequence>
    <NextCube {f}cube="{{cube}}" pose="{{p}}"/>
    <ForceSuccess>
      <Fallback name="store_or_skip">
        <Sequence name="store">
          {pose}
          <RetryUntilSuccessful num_attempts="2" name="pick"><Sequence><Approach target="{{p}}"/><Grasp target="{{p}}"/></Sequence></RetryUntilSuccessful>
          {via[0]}<Carry/>
          <Fallback name="drop"><ReplaySegment recording="{rec}"/><PlaceAt target="{hand}" record_as="{rec}"/></Fallback>{via[1]}
          <MarkDone cube="{{cube}}"/>
        </Sequence>
        <RecordFailure cube="{{cube}}"/>
      </Fallback>
    </ForceSuccess>
  </Sequence>
</KeepRunningUntilFailure>'''


def _loop(work, tries):
    return f'''<RetryUntilSuccessful num_attempts="{tries}" name="look_and_work">
  <Sequence>
    <Home/>
    <LocateObjects box_pose="{{box}}"/>
    <Fallback name="finished_or_work">
      <Inverter><HasNextCube/></Inverter>
      <ForceFailure name="look_again">{work}</ForceFailure>
    </Fallback>
  </Sequence>
</RetryUntilSuccessful>'''


def _doc(xml):
    return f'<root BTCPP_format="4" main_tree_to_execute="Main"><BehaviorTree ID="Main">{xml}</BehaviorTree></root>'


_first = [c for c in RIGHT if c != 'cube_black']
_sort = f'''<Fallback name="others_first_then_black">
  <Sequence>
    <HasNextCube only="{';'.join([*LEFT, *_first])}"/>
    <ForceSuccess>{_cube(';'.join(LEFT), 'box_left', 'drop_left')}</ForceSuccess>
    <ForceSuccess>{_cube(';'.join(_first), 'box_right', 'drop_right')}</ForceSuccess>
  </Sequence>
  {_cube('cube_black', 'box_right', 'drop_right')}
</Fallback>'''
# there, and back the same way if the cube is still held after a failure: it would be put back right across the area
_a, _b = (f'<RetryUntilSuccessful num_attempts="3"><MoveVia x="0.41" y="{y}"/></RetryUntilSuccessful>' for y in (-0.12, 0.04))
_via = (f'{_a}<Fallback name="past_the_area_or_back"><Sequence>{_b}', f'</Sequence><ForceFailure><Sequence name="go_back">{_b}{_a}</Sequence></ForceFailure></Fallback>')

TREES = {
    SORT.name: _doc(_loop(_sort, 13)),
    INTRUSION.name: _doc('<PauseUnlessClear>' + _loop(_cube('', 'box_left', 'drop', hand='{box}'), 7) + '</PauseUnlessClear>'),
    KEEP.name: _doc(_loop(_cube('', 'box_left', 'drop', via=_via, hand='{box}'), 7)),
}
