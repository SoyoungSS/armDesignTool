import unittest
from validate import dominates, fronts, survival, score


def row(objectives, feasible=True, violation=0, parameters=(200,200)):
    return dict(objectives=objectives, screen_feasible=feasible, violation=violation, parameters_mm=list(parameters))


class SearchTests(unittest.TestCase):
    def test_feasibility_precedes_objectives(self):
        good=row([100,100,100])
        bad=row([0,0,0],False,1)
        self.assertTrue(dominates(good,bad))
        self.assertFalse(dominates(bad,good))
        self.assertEqual(fronts([bad,good]),[[1],[0]])

    def test_pareto_tradeoffs_and_dominated_solution(self):
        pop=[row([1,3,2]),row([3,1,2]),row([4,4,4]),row([1,3,2])]
        self.assertEqual(fronts(pop),[[0,1,3],[2]])
        self.assertEqual(len(survival(pop,2)),2)

    def test_both_infeasible_use_violation(self):
        self.assertTrue(dominates(row(None,False,.1),row(None,False,1)))

    def test_fixed_scale_score_ignores_other_candidates(self):
        candidate=row([4,.8,.5])
        old=score(candidate)
        survival([candidate,row([100,100,100])],1)
        self.assertEqual(score(candidate),old)


if __name__=='__main__':
    unittest.main()
