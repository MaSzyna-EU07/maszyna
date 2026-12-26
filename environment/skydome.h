#pragma	once

#include <array>

// sky gradient based on "A practical analytic model for daylight" 
// by A. J. Preetham Peter Shirley Brian Smits (University of Utah)

class CSkyDome {
public:
    explicit CSkyDome( int const Tesselation = 54 );
	~CSkyDome();
	void Generate();
	void RebuildColors();

	bool SetSunPosition( glm::vec3 const &Direction );
	
	void SetTurbidity( const float Turbidity = 5.0f );
	void SetExposure( const bool Linearexposure, const float Expfactor );		
    void SetOvercastFactor( const float Overcast = 0.0f );

	// update skydome
    void Update( glm::vec3 const &Sun );

    // retrieves average colour of the sky dome
    glm::vec3 GetAverageColor() const { return m_averagecolour * 8.f / 6.f; }
    glm::vec3 GetAverageHorizonColor() const { return m_averagehorizoncolour; }

    std::vector<glm::vec3> const & vertices() const {
        return m_vertices; }
    std::vector<glm::vec3> & colors() {
        return m_colours; }
    std::vector<glm::vec3> const & colors() const {
        return m_colours; }
    std::vector<std::uint16_t> const & indices() const {
        return m_indices; }
    auto const & is_dirty() const { return m_dirty; }
    auto & is_dirty() { return m_dirty; }

private:
	// shading parametrs
    glm::vec3 m_sundirection;
    float m_thetasun;
    float m_phisun;
    float m_turbidity;
    bool m_linearexpcontrol;
    float m_expfactor;
    float m_overcast;
    glm::vec3 m_averagecolour;
    glm::vec3 m_averagehorizoncolour;

	// data
    int const m_tesselation;
    std::vector<glm::vec3> m_vertices;
    std::vector<std::uint16_t> m_indices;
    std::vector<glm::vec3> m_colours;
    bool m_dirty { true }; // indicates sync state between simulation and gpu sides

	static std::array<std::array<float, 2>, 5> m_distributionluminance;
    static std::array<std::array<float, 2>, 5> m_distributionxcomp;
    static std::array<std::array<float, 2>, 5> m_distributionycomp;

    static std::array<std::array<float, 4>, 3> m_zenithxmatrix;
    static std::array<std::array<float, 4>, 3> m_zenithymatrix;
	
	// coloring
	void GetPerez( float *Perez, std::array<std::array<float, 2>, 5> const &Distribution, const float Turbidity ) const;
	float GetZenith( std::array<std::array<float, 4>, 3> const &Zenithmatrix, const float Theta, const float Turbidity ) const;		
	float PerezFunctionO1( float const Perezcoeffs[ 5 ], const float Thetasun, const float Zenithval ) const;
	float PerezFunctionO2( float const Perezcoeffs[ 5 ], const float Icostheta, const float Gamma, const float Cosgamma2, const float Zenithval ) const;
};

