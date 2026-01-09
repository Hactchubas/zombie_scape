
pub trait Vector where Self: Sized {
    fn new(dims: Vec<f32>) -> Self;
    fn get(&self, index: usize) -> Option<f32>;
    /// Return the number of dimensions of a Vector
    fn cardinality(&self) -> usize;
    /// Return if the value of dimension { r } is positive
    fn signal_in_r(&self, r: usize) -> bool;
    /// Return the modulus of Self
    fn modulus(&self) -> f32;
    /// Return the unitary vector of Self
    fn unit(&self) -> Self;
    fn cross(&self, other: &Self) -> Self;
    fn dot(&self, other: &Self) -> f32;
    fn projected_at(&self, other: &Self) -> Self;
    fn decompose(&self, other: &Self) -> (Self, Self);
    fn parameterized_reaction(&self, alpha: f32, other: &Self, beta: f32) -> Self;
    fn normalized(&self) -> Self;
    fn angle_dot(&self, other: &Self) -> f32;
    fn angle_cross(&self, other: &Self) -> f32;
    fn angle_both(&self, other: &Self) -> f32;
    fn angle_between(&self, other: &Self, method: usize) -> f32;
    fn pseudo_angle(&self) -> f32;
    /// Calcula o pseudoângulo entre dois vetores no quadrado [0,8)
    fn pseudo_angle_between(&self, other: Self) -> f32;
}

