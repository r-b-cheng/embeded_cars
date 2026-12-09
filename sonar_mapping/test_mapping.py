import unittest, tempfile, pathlib, math
import numpy as np
from mapping import Grid,move,run,wrap,relative,optimize
from field_replay import parse_tsv,collect
from experiment import SCENES,simulate

class Tests(unittest.TestCase):
    def test_straight_and_pivot(self):
        self.assertTrue(np.allclose(move(np.zeros(3),(.2,0)),[.2,0,0]))
        self.assertTrue(np.allclose(move(np.zeros(3),(0,math.pi/2)),[0,0,math.pi/2]))
    def test_noecho_and_behind(self):
        g=Grid();g.update(np.zeros(3),[(0,None,1)],'C');self.assertFalse(g.seen.any())
        g.update(np.zeros(3),[(0,.6,1)],'C');self.assertTrue(g.seen.any());self.assertFalse(g.seen[g.X>.8].any())
    def test_independent_carving(self):
        g=Grid();p=np.zeros(3);g.update(p,[(0,1.,1)],'D');n=g.nfree.copy()
        g.update(p,[(0,1.,1)],'D');self.assertTrue(np.array_equal(n,g.nfree))
    def test_wrap(self):self.assertAlmostEqual(wrap(math.pi+.1),-math.pi+.1)
    def test_loop(self):
        p=np.array([[0.,0.,0.],[.5,.0,0.],[.04,.02,.03]]);r,ok=optimize(p,None,np.zeros(3));self.assertTrue(ok);self.assertLess(np.linalg.norm(r[-1]),np.linalg.norm(p[-1]));self.assertTrue(np.array_equal(r[0],p[0]))
    def test_replay_repeat(self):
        frames,_,start=simulate(SCENES[-1],100);a=run(frames,'C',start);b=run(frames,'C',start);self.assertTrue(np.array_equal(a['prob'],b['prob']));self.assertTrue(np.array_equal(a['track'],b['track']))
    def test_tsv_protocol_fixture(self):
        lines=[]
        for k in range(51):
            n=[0]*70;n[0]=k;n[1]=0;n[20]=k*100;n[24]=1;n[4]=0
            for j,b in zip((5,10,15),(0,35,-35)):
                n[j:j+5]=[k*100,800,0,0,b]
            lines.append(f'{k*100}\t{k}\t{k} K Q\tT '+ ' '.join(map(str,n)))
        with tempfile.TemporaryDirectory() as d:
            p=pathlib.Path(d)/'test.tsv';p.write_text('\n'.join(lines));f,start=collect(parse_tsv(p));self.assertEqual(len(f),1);self.assertEqual(len(f[0]['scan']),3)
            p.write_text('\n'.join(lines)+'\n0\t0\t#GAP\tbad');self.assertRaises(ValueError,parse_tsv,p)

if __name__=='__main__':unittest.main()
