"""Collision pair selection for the full RS00 finger sweep."""

HAND=('6','7','mount','grip','finger')
def pairs():
    P=[]
    body=['chassis','column','mast','carriage','torso2','torso3','head1','head2']
    for s in 'LR':
        for a in ('2','3','4','5','6','7','mount','grip','finger'):
            for b in body:
                if a=='2' and b in('torso3','head1','carriage','torso2'): continue
                P.append((s+a,b,'arm-body'))
        for a in ('7','mount','grip','finger'):
            for b in '1','2','3': P.append((s+a,s+b,'same arm'))
        for a in '56':
            for b in '12': P.append((s+a,s+b,'same arm'))
        for a in ('grip','finger','mount'): P.append((s+a,s+'4','same arm'))
    for a in ('2','3','4','5')+HAND:
        for b in ('2','3','4','5')+HAND: P.append(('L'+a,'R'+b,'hand-hand' if a in HAND and b in HAND else 'arm-arm'))
    for a in('torso3','head1','head2'):
        for b in('column','mast'): P.append((a,b,'torso-column'))
    return P
