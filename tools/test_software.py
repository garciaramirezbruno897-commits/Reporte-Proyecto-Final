from software_reference import *
import random
r=random.Random(42)
for k in range(506):
    w=[r.randrange(16) if r.random()<.5 else 1 for _ in EDGES]
    if k==0:w=[1]*112
    if k==1:w=[0]*112
    o,d=r.randrange(64),r.randrange(64)
    c,p=bellman_parallel(o,d,w)
    assert c==dijkstra(o,d,w)[0]
    if p:
        assert p[0]==o and p[-1]==d
        costs=[w[INDEX[tuple(sorted((a,b)))]] for a,b in zip(p,p[1:])]
        assert all(costs) and sum(costs)==c
assert bellman_parallel(0,63,[1]*112)[0]==14
assert bellman_parallel(0,63,[0]*112)==(None,[])
print('PASS 506 randomized/reference cases and 2 fixed cases')
