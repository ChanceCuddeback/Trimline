use alloc::vec::Vec;
use core::{cmp::Ordering, task::Poll};

use num_traits::float::FloatCore;
use skeg::{
    Anytime, Controller, Elapsed,
    real::{Real, real},
};

use super::{NoWay, Query, Route, Space};

/// Finds a way through any [`Space`] by trying random places.
///
/// It grows a tree of clear legs from the start. Each new place gets connected in the best way, and its neighbors go over it if that is shorter for them. So
/// the way gets better the longer it runs, and gets close to the shortest one. How long that takes grows quickly with the number of dimensions and with narrow gaps.
///
/// If the goal can be seen from the start, it goes straight there, and is done at once.
///
/// It takes the same random numbers for each query, so that the same query gives the same way. For another try, take another seed.
///
/// [`begin`](Anytime::begin) says `false` if the start or the goal is blocked, and [`problem`](Self::problem) which one. Then each portion tries one place. Its work is limited by the number of places so far: it
/// measures the distance to and from all of them, and checks a few dozen legs. A [`Route`] that is not complete does not mean that there is no way.
#[derive(Clone, Debug)]
#[doc(alias = "sampling")]
#[doc(alias = "RRT*")]
pub struct RrtStar<P: Space> {
    space: P,
    reach: P::Scalar,
    tries: usize,
    seed: u64,
    random: Random,
    tree: Vec<Node<P::State, P::Scalar>>,
    /// Places that see the goal, and how far it is.
    exits: Vec<(usize, P::Scalar)>,
    goal: Option<P::State>,
    problem: Option<NoWay>,
    tried: usize,
    /// Only to save allocations.
    near: Vec<(P::Scalar, usize)>,
    changed: Vec<usize>,
}

#[derive(Clone, Debug)]
struct Node<X, T> {
    state: X,
    /// From the start, along the tree.
    length: T,
    parent: Option<usize>,
    /// All children of a node are in a list: the first one, and for each the next one.
    child: Option<usize>,
    sibling: Option<usize>,
}

impl<P: Space> RrtStar<P> {
    /// Looks for ways in this space.
    ///
    /// New legs are up to `reach` long, in the unit of [`distance`](Space::distance). Take about the size of the obstacles. It tries `tries` places at most, and keeps
    /// each one that it can get to.
    ///
    /// # Panics
    ///
    /// If `reach` is not above 0 or not finite.
    #[must_use]
    pub fn new(space: P, reach: P::Scalar, tries: usize, seed: u64) -> Self {
        assert!(
            reach > real(0.0) && FloatCore::is_finite(reach),
            "legs must have a length above 0"
        );
        Self {
            space,
            reach,
            tries,
            seed,
            random: Random(seed),
            tree: Vec::new(),
            exits: Vec::new(),
            goal: None,
            problem: None,
            tried: 0,
            near: Vec::new(),
            changed: Vec::new(),
        }
    }

    /// Why the last search could not even start. `None` if it did. It never says [`Unreachable`](NoWay::Unreachable), because it cannot know that.
    #[must_use]
    pub const fn problem(&self) -> Option<NoWay> {
        self.problem
    }

    /// The space.
    #[must_use]
    pub const fn space(&self) -> &P {
        &self.space
    }

    /// Adds a place to the tree if nothing is in the way, and notes if it sees the goal.
    fn try_place(&mut self) {
        let random = &mut self.random;
        let place = self.space.sample(|| random.next());
        let distances = self.tree.iter().enumerate();
        let distances = distances.map(|(i, node)| (self.space.distance(&node.state, &place), i));
        let Some((distance, nearest)) = distances
            .filter(|(distance, _)| FloatCore::is_finite(*distance))
            .min_by(shorter)
        else {
            return;
        };
        let start = &self.tree[nearest].state;
        let place = if distance > self.reach {
            self.space.between(start, &place, self.reach / distance)
        } else {
            place
        };
        let first_leg = self.space.distance(start, &place);
        // NaN is not above 0 either.
        let is_new = first_leg > real(0.0) && FloatCore::is_finite(first_leg);
        if !is_new || !self.space.is_clear(start, &place) {
            return;
        }

        // More neighbors than 2e ln(n), which is enough to get to the shortest way in the end.
        let count = 4 * (self.tree.len().ilog2() as usize + 1);
        let mut near = core::mem::take(&mut self.near);
        near.clear();
        near.extend(self.tree.iter().enumerate().filter_map(|(i, node)| {
            let distance = self.space.distance(&node.state, &place);
            FloatCore::is_finite(distance).then_some((distance, i))
        }));
        if near.len() > count {
            near.select_nth_unstable_by(count, shorter);
            near.truncate(count);
        }
        for (length, i) in &mut near {
            *length += self.tree[*i].length;
        }
        near.sort_unstable_by(shorter);

        let known = (self.tree[nearest].length + first_leg, nearest);
        let (length, parent) = near
            .iter()
            .copied()
            .take_while(|(length, _)| *length < known.0)
            .find(|(_, i)| self.space.is_clear(&self.tree[*i].state, &place))
            .unwrap_or(known);
        let new = self.tree.len();
        self.tree.push(Node {
            state: place.clone(),
            length,
            parent: None,
            child: None,
            sibling: None,
        });
        self.attach(new, parent);

        for (_, i) in &near {
            let other = &self.tree[*i];
            let through = length + self.space.distance(&place, &other.state);
            if through < other.length
                && self.space.is_clear(&place, &other.state)
                && !self.is_before(*i, new)
            {
                self.detach(*i);
                self.attach(*i, new);
                self.shift(*i, through - self.tree[*i].length);
            }
        }
        self.near = near;

        if let Some(goal) = &self.goal
            && self.space.is_clear(&place, goal)
        {
            self.exits.push((new, self.space.distance(&place, goal)));
        }
    }

    /// Whether the way to `node` goes over `other`. It must not become a circle.
    fn is_before(&self, other: usize, node: usize) -> bool {
        let mut way = core::iter::successors(Some(node), |i| self.tree[*i].parent);
        way.any(|i| i == other)
    }

    fn attach(&mut self, node: usize, parent: usize) {
        let first = self.tree[parent].child.replace(node);
        self.tree[node].sibling = first;
        self.tree[node].parent = Some(parent);
    }

    fn detach(&mut self, node: usize) {
        let next = self.tree[node].sibling.take();
        let Some(parent) = self.tree[node].parent.take() else {
            return;
        };
        if self.tree[parent].child == Some(node) {
            self.tree[parent].child = next;
            return;
        }
        let mut before = self.tree[parent].child;
        while let Some(i) = before {
            before = self.tree[i].sibling;
            if before == Some(node) {
                self.tree[i].sibling = next;
                return;
            }
        }
    }

    /// Changes the length to a node, and to all that come after it.
    fn shift(&mut self, node: usize, change: P::Scalar) {
        self.changed.clear();
        self.changed.push(node);
        while let Some(i) = self.changed.pop() {
            self.tree[i].length += change;
            let mut child = self.tree[i].child;
            while let Some(i) = child {
                self.changed.push(i);
                child = self.tree[i].sibling;
            }
        }
    }

    /// The best way so far.
    fn route(&mut self) -> Option<Route<P::State, P::Scalar>> {
        let goal = self.goal.take()?;
        let ways = self.exits.iter();
        let ways = ways.map(|(i, distance)| (self.tree[*i].length + *distance, *i));
        let best = ways.min_by(shorter);
        let is_complete = best.is_some();
        let (length, end) = best.or_else(|| {
            let left = self.tree.iter().enumerate();
            let left = left.map(|(i, node)| (self.space.distance(&node.state, &goal), i));
            let (_, end) = left.min_by(shorter)?;
            Some((self.tree[end].length, end))
        })?;
        let mut points = Vec::new();
        if is_complete {
            points.push(goal);
        }
        let way = core::iter::successors(Some(end), |i| self.tree[*i].parent);
        points.extend(way.map(|i| self.tree[i].state.clone()));
        points.reverse();
        Some(Route {
            points,
            length,
            is_complete,
        })
    }
}

impl<P: Space> Controller for RrtStar<P> {
    type Scalar = P::Scalar;
    type Input = Query<P::State>;
    type Output = Route<P::State, P::Scalar>;
    /// It remembers nothing from one search to the next.
    type State = ();

    fn step(&mut self, input: &Self::Input, time: Elapsed<P::Scalar>) -> Option<Self::Output> {
        self.begin(input, time).then(|| self.finish()).flatten()
    }

    fn state(&self) {}

    fn restore(&mut self, (): ()) {}
}

impl<P: Space> Anytime for RrtStar<P> {
    fn begin(&mut self, input: &Self::Input, time: Elapsed<P::Scalar>) -> bool {
        self.goal = None;
        let Query { from, to } = input;
        let distance = self.space.distance(from, to);
        self.problem = if !(time.is_valid() && FloatCore::is_finite(distance)) {
            Some(NoWay::Nonsense)
        } else if !self.space.is_clear(from, from) {
            Some(NoWay::StartBlocked)
        } else if !self.space.is_clear(to, to) {
            Some(NoWay::GoalBlocked)
        } else {
            None
        };
        if self.problem.is_some() {
            return false;
        }
        self.random = Random(self.seed);
        self.tried = 0;
        self.tree.clear();
        self.tree.push(Node {
            state: from.clone(),
            length: real(0.0),
            parent: None,
            child: None,
            sibling: None,
        });
        self.exits.clear();
        if self.space.is_clear(from, to) {
            self.exits.push((0, distance));
            self.wrap_up();
        }
        self.goal = Some(to.clone());
        true
    }

    fn advance(&mut self) -> Poll<Option<Self::Output>> {
        if self.goal.is_none() || self.tried >= self.tries {
            return Poll::Ready(self.route());
        }
        self.tried += 1;
        self.try_place();
        Poll::Pending
    }

    fn wrap_up(&mut self) {
        self.tried = self.tries;
    }
}

/// Which way is shorter. There is no NaN among them.
fn shorter<T: Real>(a: &(T, usize), b: &(T, usize)) -> Ordering {
    let lengths = a.0.partial_cmp(&b.0).unwrap_or(Ordering::Equal);
    lengths.then(a.1.cmp(&b.1))
}

/// Numbers that look random and are the same each time. (This is `SplitMix64`.)
#[derive(Clone, Debug)]
struct Random(u64);

impl Random {
    /// From 0 up to 1, with 24 bits, so that `f32` and `f64` get the same.
    fn next<T: Real>(&mut self) -> T {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut x = self.0;
        x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        x ^= x >> 31;
        real((x >> 40) as f64 / 16_777_216.0)
    }
}
